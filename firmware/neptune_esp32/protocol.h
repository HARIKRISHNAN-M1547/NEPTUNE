// protocol.h - NEPTUNE Pi <-> ESP32 serial protocol, plain C++ (no Arduino calls),
// so the same code can be compiled and tested on a PC (see firmware/test/).
// Must stay in step with common/esp32_protocol.py  (frame format described there).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NP_PROTOCOL_VERSION "1"
#define NP_MAX_LINE 160
#define NP_N_THRUSTERS 8
#define NP_TEMP_INVALID (-32768)

#define NP_FLAG_ARMED     (1 << 0)
#define NP_FLAG_WATCHDOG  (1 << 1)
#define NP_FLAG_ADS_FAULT (1 << 2)
#define NP_FLAG_TEMP_FAULT (1 << 3)
#define NP_FLAG_PCA_FAULT (1 << 4)

struct NpCmd {
  uint16_t seq;
  uint8_t arm;
  int16_t permille[NP_N_THRUSTERS];
  uint8_t servo;
};

// XOR of the bytes in [s, s+n)
static inline uint8_t np_checksum(const char *s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

static inline int np_hex(char c) {                 // uppercase hex only, like the Python side
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Check "$payload*CS" (no newline). On success returns the payload length and sets *payload.
static inline int np_check_frame(const char *line, const char **payload) {
  size_t n = strlen(line);
  if (n < 6 || n > NP_MAX_LINE) return -1;
  if (line[0] != '$' || line[n - 3] != '*') return -1;
  int h1 = np_hex(line[n - 2]), h2 = np_hex(line[n - 1]);
  if (h1 < 0 || h2 < 0) return -1;
  size_t plen = n - 4;
  if (np_checksum(line + 1, plen) != (uint8_t)(h1 * 16 + h2)) return -1;
  *payload = line + 1;
  return (int)plen;
}

// Parse one integer field at *p (inside [*p, end)). Not-last fields must be followed by ',';
// the last field must end exactly at 'end' (so a trailing comma or extra text is rejected).
static inline bool np_next_int(const char **p, const char *end, long lo, long hi, long *out, bool last) {
  if (*p >= end) return false;
  if (!(**p == '-' || (**p >= '0' && **p <= '9'))) return false;   // no spaces, no '+'
  char *e;
  long v = strtol(*p, &e, 10);
  if (e == *p || e > end) return false;
  if (v < lo || v > hi) return false;
  if (last) {
    if (e != end) return false;
  } else {
    if (e >= end || *e != ',') return false;
    e++;
  }
  *p = e;
  *out = v;
  return true;
}

// $CMD,<seq>,<arm>,<t1..t8>,<servo>   -> true and *out filled if the frame is valid
static inline bool np_parse_cmd(const char *line, NpCmd *out) {
  const char *pl;
  int plen = np_check_frame(line, &pl);
  if (plen < 4 || strncmp(pl, "CMD,", 4) != 0) return false;
  const char *p = pl + 4, *end = pl + plen;
  long v;
  NpCmd tmp;
  if (!np_next_int(&p, end, 0, 65535, &v, false)) return false;
  tmp.seq = (uint16_t)v;
  if (!np_next_int(&p, end, 0, 1, &v, false)) return false;
  tmp.arm = (uint8_t)v;
  for (int i = 0; i < NP_N_THRUSTERS; i++) {
    if (!np_next_int(&p, end, -1000, 1000, &v, false)) return false;
    tmp.permille[i] = (int16_t)v;
  }
  if (!np_next_int(&p, end, 0, 180, &v, true)) return false;
  tmp.servo = (uint8_t)v;
  *out = tmp;                                    // only touched when the whole frame is valid
  return true;
}

// $PING,<seq>
static inline bool np_parse_ping(const char *line, uint16_t *seq) {
  const char *pl;
  int plen = np_check_frame(line, &pl);
  if (plen < 5 || strncmp(pl, "PING,", 5) != 0) return false;
  const char *p = pl + 5, *end = pl + plen;
  long v;
  if (!np_next_int(&p, end, 0, 65535, &v, true)) return false;
  *seq = (uint16_t)v;
  return true;
}

// Build "$<payload>*CS\n" into buf. Returns length or -1 if it does not fit.
static inline int np_finish(char *buf, size_t size, const char *payload) {
  int n = snprintf(buf, size, "$%s*%02X\n", payload, np_checksum(payload, strlen(payload)));
  return (n > 0 && (size_t)n < size) ? n : -1;
}

static inline int np_build_tel(char *buf, size_t size, uint16_t seq, uint32_t ms, const int16_t adc[4],
                               int16_t temp_c100, uint8_t flags, uint16_t bad) {
  char pl[NP_MAX_LINE];
  snprintf(pl, sizeof pl, "TEL,%u,%lu,%d,%d,%d,%d,%d,%u,%u", (unsigned)seq, (unsigned long)ms,
           adc[0], adc[1], adc[2], adc[3], (int)temp_c100, (unsigned)flags, (unsigned)bad);
  return np_finish(buf, size, pl);
}
static inline int np_build_boot(char *buf, size_t size, const char *firmware) {
  char pl[NP_MAX_LINE];
  snprintf(pl, sizeof pl, "BOOT,%s,%s", firmware, NP_PROTOCOL_VERSION);
  return np_finish(buf, size, pl);
}
static inline int np_build_pong(char *buf, size_t size, uint16_t seq) {
  char pl[NP_MAX_LINE];
  snprintf(pl, sizeof pl, "PONG,%u", (unsigned)seq);
  return np_finish(buf, size, pl);
}
static inline int np_build_evt(char *buf, size_t size, const char *code, const char *text) {
  char clean[81];
  size_t i = 0;
  for (; text[i] && i < 80; i++) { char c = text[i]; clean[i] = (c == ',' || c == '*' || c == '$' || c == '\n' || c == '\r') ? ' ' : c; }
  clean[i] = 0;
  char pl[NP_MAX_LINE];
  snprintf(pl, sizeof pl, "EVT,%s,%s", code, clean);
  return np_finish(buf, size, pl);
}

// Collects characters into lines. feed() returns true when a complete line is ready in line().
struct NpLineReader {
  char buf[NP_MAX_LINE + 2];
  size_t len = 0;
  bool overflow = false;
  uint16_t bad = 0;                                      // lines that were too long
  bool feed(char c) {
    if (c == '\r') return false;
    if (c == '\n') {
      bool ok = !overflow && len > 0;
      if (overflow) bad++;
      buf[len] = 0;
      size_t n = len; len = 0; overflow = false;
      return ok && n > 0;
    }
    if (len >= NP_MAX_LINE) { overflow = true; return false; }
    buf[len++] = c;
    return false;
  }
  const char *line() const { return buf; }
};
