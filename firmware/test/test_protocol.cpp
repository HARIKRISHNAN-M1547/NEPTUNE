// Host test for protocol.h and safety.h.
//   g++ -std=c++17 -Wall -Wextra -I../neptune_esp32 test_protocol.cpp -o test_protocol && ./test_protocol
// The frames below were produced by common/esp32_protocol.py (the Python side).
#include <cassert>
#include <cstdio>
#include "protocol.h"
#include "safety.h"

static int passed = 0;
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main() {
  NpCmd c;
  // 1. a frame made by Python is accepted and decoded
  CHECK(np_parse_cmd("$CMD,12,1,500,500,500,500,0,0,0,0,90*5D", &c));
  CHECK(c.seq == 12 && c.arm == 1 && c.servo == 90);
  CHECK(c.permille[0] == 500 && c.permille[3] == 500 && c.permille[4] == 0);
  passed++;
  // 2. negative values and limits
  char f[200];
  snprintf(f, sizeof f, "CMD,65535,0,-1000,1000,-1,1,0,0,0,0,0");
  char line[220]; snprintf(line, sizeof line, "$%s*%02X", f, np_checksum(f, strlen(f)));
  CHECK(np_parse_cmd(line, &c) && c.seq == 65535 && c.permille[0] == -1000 && c.permille[1] == 1000 && c.permille[2] == -1);
  passed++;
  // 3. corruption is rejected
  CHECK(!np_parse_cmd("$CMD,12,1,500,500,500,500,0,0,0,0,90*5E", &c));      // wrong checksum
  CHECK(!np_parse_cmd("$CMD,12,1,500,500,500,500,0,0,0,0,91*5D", &c));      // data changed
  CHECK(!np_parse_cmd("$CMD,12,1,500,500,500,500,0,0,0,0,90*5d", &c));      // lowercase hex
  CHECK(!np_parse_cmd("CMD,12,1,500,500,500,500,0,0,0,0,90*5D", &c));        // no '$'
  CHECK(!np_parse_cmd("", &c));
  CHECK(!np_parse_cmd("$*00", &c));
  NpCmd keep; memset(&keep, 0x55, sizeof keep); NpCmd before = keep;
  CHECK(!np_parse_cmd("$CMD,12,1,500,500,500,500,0,0,0,0,91*5D", &keep) && memcmp(&keep, &before, sizeof keep) == 0);
  passed++;
  // 4. out of range / wrong field count (valid checksum, bad content)
  const char *bads[] = {"CMD,1,1,1001,0,0,0,0,0,0,0,90", "CMD,1,2,0,0,0,0,0,0,0,0,90", "CMD,1,1,0,0,0,0,0,0,0,0,181",
                        "CMD,1,1,0,0,0", "CMD,1,1,0,0,0,0,0,0,0,0,90,5", "CMD,x,1,0,0,0,0,0,0,0,0,90", "CMD,1,1,0,0,0,0,0,0,0,0,", "CMD,1,1,0,0,0,0,0,0,0,0,90,", "CMD,1,1,0,0,0,0,0,0,0,0,9 0", "CMD,1,1,0,0,0,0,0,0,0,0,90x"};
  for (const char *b : bads) { snprintf(line, sizeof line, "$%s*%02X", b, np_checksum(b, strlen(b))); CHECK(!np_parse_cmd(line, &c)); }
  passed++;
  // 5. frames the ESP32 sends are byte-identical to Python's
  char out[NP_MAX_LINE]; int16_t adc[4] = {5400, 8200, 11000, 7300};
  CHECK(np_build_tel(out, sizeof out, 12, 4021, adc, 2850, 1, 0) > 0);
  CHECK(strcmp(out, "$TEL,12,4021,5400,8200,11000,7300,2850,1,0*44\n") == 0);
  int16_t adc2[4] = {100, -2, 32767, -32768};
  CHECK(np_build_tel(out, sizeof out, 5, 123456, adc2, 2512, 5, 3) > 0);
  CHECK(strncmp(out, "$TEL,5,123456,100,-2,32767,-32768,2512,5,3*", 43) == 0);
  CHECK(np_build_evt(out, sizeof out, "ADS", "bad, value * here $ ok") > 0);
  {                                                                          // text must not add fields
    const char *pl; int n = np_check_frame(strtok(out, "\n"), &pl);
    int commas = 0; for (int i = 0; i < n; i++) if (pl[i] == ',') commas++;
    CHECK(n > 0 && commas == 2 && strncmp(pl, "EVT,ADS,", 8) == 0);
  }
  passed++;
  // 6. ping
  uint16_t seq = 0;
  snprintf(line, sizeof line, "$PING,77*%02X", np_checksum("PING,77", 7));
  CHECK(np_parse_ping(line, &seq) && seq == 77);
  passed++;
  // 7. line reader: normal line, CRLF, garbage, overflow
  NpLineReader r; int lines = 0;
  const char *stream = "junk\r\n$PING,1*XX\n";
  for (const char *p = stream; *p; p++) if (r.feed(*p)) lines++;
  CHECK(lines == 2);
  for (int i = 0; i < 400; i++) r.feed('A');
  CHECK(!r.feed('\n') && r.bad == 1);
  CHECK(r.feed('x') == false && r.feed('\n') == true);                       // recovers after overflow
  passed++;
  // 8. safety: boot state, arming, slew, watchdog, disarm
  NpSafety s;
  CHECK(!s.update(1000));                                                    // nothing yet
  NpCmd cmd = {}; cmd.arm = 1; cmd.permille[0] = 1000; cmd.permille[1] = -1000; cmd.permille[2] = 20;
  s.onCmd(1000, cmd);
  s.update(1010);                                                            // 10 ms: at most 30 permille
  CHECK(s.out[0] > 0 && s.out[0] <= 31 && s.out[1] < 0 && s.out[1] >= -31);
  CHECK(s.out[2] == 0);                                                      // inside the dead band
  for (uint32_t t = 1020; t <= 1400; t += 10) { s.onCmd(t, cmd); s.update(t); }
  CHECK(s.out[0] == 1000 && s.out[1] == -1000);                              // reached full after the ramp
  s.update(1400 + NP_WATCHDOG_MS + 20);                                      // commands stopped
  CHECK(s.watchdog && s.out[0] == 0 && s.out[1] == 0);                       // instantly zero, no ramp
  s.onCmd(2000, cmd); CHECK(!s.watchdog);                                    // next valid command clears it
  s.update(2010); CHECK(s.out[0] > 0);
  cmd.arm = 0; s.onCmd(2020, cmd); s.update(2021);
  CHECK(s.out[0] == 0 && !s.armed);                                          // disarm: instant zero
  passed++;
  // 9. direction change: output must move gradually through zero (never jump from + to -)
  NpSafety d; cmd.arm = 1; cmd.permille[0] = 1000; d.onCmd(0, cmd);
  for (uint32_t tm = 10; tm <= 500; tm += 10) { d.onCmd(tm, cmd); d.update(tm); }
  CHECK(d.out[0] == 1000);
  cmd.permille[0] = -1000;
  int prev = d.out[0], biggest = 0; bool wentNegative = false;
  for (uint32_t tm = 510; tm <= 1400; tm += 10) {
    d.onCmd(tm, cmd); d.update(tm);
    int step = d.out[0] > prev ? d.out[0] - prev : prev - d.out[0];
    if (step > biggest) biggest = step;
    if (d.out[0] < 0) wentNegative = true;
    prev = d.out[0];
  }
  CHECK(biggest <= 31);                                                      // 3000 permille/s * 10 ms = 30
  CHECK(wentNegative && d.out[0] == -1000);
  passed++;
  printf("%d groups of checks passed\n", passed);
  return 0;
}
