/*
  NEPTUNE ESP32-S3 firmware  (XIAO ESP32-S3, Arduino framework)

  *** UNTESTED ON HARDWARE. ***  It has only been compiled against stand-in libraries on a PC.
  The protocol and safety logic (protocol.h, safety.h) are tested on a PC against the Python side.
  First tests: propellers REMOVED, bench power supply with current limit, one thruster at a time
  (pi/thruster_bench.py).

  Job:  - receives $CMD frames from the Raspberry Pi over USB serial, drives 8 thrusters
          through a PCA9685 + 4 SmartElex 15D dual motor drivers
        - reads the ADS1115 (4 analog sensors) and the DS18B20, sends $TEL 10 times a second
        - SAFETY: boots disarmed; no valid command for 500 ms -> all thrusters zero

  Pin plan (from the spec sheet; CHECK against your wiring):
        I2C: SDA = D4, SCL = D5          PCA9685 0x40, ADS1115 0x48
        DS18B20 data = PIN_DS18B20 (below, NOT decided yet - change it)
        thruster Ti: PCA9685 channel 2*(i-1) = PWM, channel 2*(i-1)+1 = DIR
        DIR full-ON = forward, DIR full-OFF = reverse
  Libraries (Library Manager): Adafruit PWM Servo Driver Library, Adafruit ADS1X15,
        OneWire, DallasTemperature.   Serial monitor: 115200 baud (USB CDC ignores the rate).
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_ADS1X15.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "protocol.h"
#include "safety.h"

#define FW_VERSION "0.1.0-untested"
#define PIN_DS18B20 D2            // TODO: set the pin you really use
#define PCA_ADDR 0x40
#define ADS_ADDR 0x48
#define PWM_FREQ_HZ 1000

Adafruit_PWMServoDriver pca(PCA_ADDR);
Adafruit_ADS1115 ads;
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds(&oneWire);

NpSafety safety;
NpLineReader reader;
uint16_t badFrames = 0;
bool pcaOk = false, adsOk = false, tempOk = false;
int16_t adc[4] = {0, 0, 0, 0};
int16_t tempC100 = NP_TEMP_INVALID;
int16_t written[NP_N_THRUSTERS];          // what the PCA9685 currently holds
uint32_t lastTick = 0, lastSensors = 0, lastTel = 0, lastRefresh = 0, lastI2cCheck = 0, tempRequestedAt = 0;
bool prevWatchdog = false, prevAdsOk = true, prevPcaOk = true;
char txbuf[NP_MAX_LINE + 8];

static void sendFrame(int n) { if (n > 0) Serial.write((const uint8_t *)txbuf, n); }
static void sendEvent(const char *code, const char *text) { sendFrame(np_build_evt(txbuf, sizeof txbuf, code, text)); }

static bool i2cPresent(uint8_t addr) { Wire.beginTransmission(addr); return Wire.endTransmission() == 0; }

// ---- thrusters -------------------------------------------------------------------
static void writeThruster(int i, int16_t permille) {
  const uint8_t pwmCh = 2 * i, dirCh = 2 * i + 1;
  if (permille >= 0) pca.setPWM(dirCh, 4096, 0);      // DIR full ON  = forward
  else               pca.setPWM(dirCh, 0, 4096);      // DIR full OFF = reverse
  int duty = abs((int)permille) * 4095 / 1000;
  if (duty <= 0) pca.setPWM(pwmCh, 0, 4096);          // PWM full off
  else           pca.setPWM(pwmCh, 0, duty);
}

static void writeOutputs(bool force) {
  if (!pcaOk) return;
  for (int i = 0; i < NP_N_THRUSTERS; i++) {
    if (force || written[i] != safety.out[i]) {
      writeThruster(i, safety.out[i]);
      written[i] = safety.out[i];
    }
  }
}

static void allZero() {
  for (int i = 0; i < NP_N_THRUSTERS; i++) { safety.out[i] = 0; safety.target[i] = 0; }
  writeOutputs(true);
}

// ---- incoming lines ----------------------------------------------------------------
static void handleLine(const char *line, uint32_t now) {
  NpCmd c;
  uint16_t seq;
  if (np_parse_cmd(line, &c)) safety.onCmd(now, c);
  else if (np_parse_ping(line, &seq)) sendFrame(np_build_pong(txbuf, sizeof txbuf, seq));
  else badFrames++;
}

static uint8_t currentFlags() {
  uint8_t f = 0;
  if (safety.armed && !safety.watchdog) f |= NP_FLAG_ARMED;
  if (safety.watchdog) f |= NP_FLAG_WATCHDOG;
  if (!adsOk) f |= NP_FLAG_ADS_FAULT;
  if (!tempOk) f |= NP_FLAG_TEMP_FAULT;
  if (!pcaOk) f |= NP_FLAG_PCA_FAULT;
  return f;
}

// ---- setup / loop ------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  uint32_t t = millis();
  while (!Serial && millis() - t < 2000) delay(10);

  Wire.begin(D4, D5);
  Wire.setClock(100000);                       // 100 kHz: slow and robust for a first test
  pcaOk = i2cPresent(PCA_ADDR) && pca.begin();
  if (pcaOk) {
    pca.setOscillatorFrequency(25000000);
    pca.setPWMFreq(PWM_FREQ_HZ);
  }
  for (int i = 0; i < NP_N_THRUSTERS; i++) written[i] = 1;     // force the first write
  allZero();                                                   // everything off at boot

  adsOk = i2cPresent(ADS_ADDR) && ads.begin(ADS_ADDR);
  if (adsOk) {
    ads.setGain(GAIN_TWOTHIRDS);               // +-6.144 V full scale = 187.5 uV per count
    ads.setDataRate(RATE_ADS1115_860SPS);
  }
  ds.begin();
  ds.setWaitForConversion(false);
  ds.requestTemperatures();
  tempRequestedAt = millis();

  sendFrame(np_build_boot(txbuf, sizeof txbuf, FW_VERSION));
  if (!pcaOk) sendEvent("ERR_PCA", "PCA9685 not found");
  if (!adsOk) sendEvent("ERR_ADS", "ADS1115 not found");
}

void loop() {
  uint32_t now = millis();

  while (Serial.available()) {
    if (reader.feed((char)Serial.read())) handleLine(reader.line(), now);
  }

  if (now - lastTick >= 10) {                  // safety + outputs every 10 ms
    lastTick = now;
    bool changed = safety.update(now);
    if (changed || now - lastRefresh > 500) { writeOutputs(now - lastRefresh > 500); lastRefresh = now; }
    if (safety.watchdog != prevWatchdog) {
      prevWatchdog = safety.watchdog;
      if (safety.watchdog) sendEvent("WATCHDOG", "no command from the Pi - thrusters stopped");
    }
  }

  if (now - lastI2cCheck >= 1000) {            // are the chips still there?
    lastI2cCheck = now;
    pcaOk = i2cPresent(PCA_ADDR);
    bool ads_now = i2cPresent(ADS_ADDR);
    if (ads_now && !adsOk) { adsOk = ads.begin(ADS_ADDR); if (adsOk) { ads.setGain(GAIN_TWOTHIRDS); ads.setDataRate(RATE_ADS1115_860SPS); } }
    else if (!ads_now) adsOk = false;
    if (adsOk != prevAdsOk) { prevAdsOk = adsOk; sendEvent(adsOk ? "OK_ADS" : "ERR_ADS", adsOk ? "ADS1115 back" : "ADS1115 lost"); }
    if (pcaOk != prevPcaOk) { prevPcaOk = pcaOk; sendEvent(pcaOk ? "OK_PCA" : "ERR_PCA", pcaOk ? "PCA9685 back" : "PCA9685 lost"); if (pcaOk) writeOutputs(true); }
  }

  if (now - lastSensors >= 100) {              // analog sensors 10 Hz
    lastSensors = now;
    if (adsOk) for (int ch = 0; ch < 4; ch++) adc[ch] = ads.readADC_SingleEnded(ch);
    else for (int ch = 0; ch < 4; ch++) adc[ch] = 0;
  }
  if (now - tempRequestedAt >= 800) {          // DS18B20: read the conversion started 800 ms ago
    float c = ds.getTempCByIndex(0);
    tempOk = c > -55.0f && c < 125.0f && c != DEVICE_DISCONNECTED_C;
    tempC100 = tempOk ? (int16_t)lroundf(c * 100.0f) : (int16_t)NP_TEMP_INVALID;
    ds.requestTemperatures();
    tempRequestedAt = now;
  }

  if (now - lastTel >= 100) {                  // telemetry 10 Hz
    lastTel = now;
    sendFrame(np_build_tel(txbuf, sizeof txbuf, safety.seq, now, adc, tempC100, currentFlags(),
                           (uint16_t)(badFrames + reader.bad)));
  }
}
