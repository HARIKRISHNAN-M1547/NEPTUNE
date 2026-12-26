// Reads commands from stdin and answers with what protocol.h does, so Python can compare.
//   "P <line>"                         -> parsed CMD fields or "REJECT"
//   "T seq ms a0 a1 a2 a3 temp flags bad" -> TEL frame text
//   "B <fw>" / "O <seq>" / "E <code> <text...>" -> BOOT / PONG / EVT frames
#include <iostream>
#include <sstream>
#include <string>
#include "protocol.h"
int main() {
  std::string l;
  char buf[NP_MAX_LINE * 2];
  while (std::getline(std::cin, l)) {
    if (l.empty()) continue;
    char k = l[0];
    std::string rest = l.size() > 2 ? l.substr(2) : "";
    if (k == 'P') {
      NpCmd c;
      if (np_parse_cmd(rest.c_str(), &c)) {
        printf("OK %u %u", c.seq, c.arm);
        for (int i = 0; i < 8; i++) printf(" %d", c.permille[i]);
        printf(" %u\n", c.servo);
      } else puts("REJECT");
    } else if (k == 'T') {
      std::istringstream in(rest);
      unsigned seq, flags, bad; unsigned long ms; int a[4], temp;
      in >> seq >> ms >> a[0] >> a[1] >> a[2] >> a[3] >> temp >> flags >> bad;
      int16_t adc[4] = {(int16_t)a[0], (int16_t)a[1], (int16_t)a[2], (int16_t)a[3]};
      np_build_tel(buf, sizeof buf, seq, ms, adc, (int16_t)temp, flags, bad);
      fputs(buf, stdout);
    } else if (k == 'B') { np_build_boot(buf, sizeof buf, rest.c_str()); fputs(buf, stdout);
    } else if (k == 'O') { np_build_pong(buf, sizeof buf, (uint16_t)atoi(rest.c_str())); fputs(buf, stdout);
    } else if (k == 'E') {
      size_t sp = rest.find(' ');
      np_build_evt(buf, sizeof buf, rest.substr(0, sp).c_str(), sp == std::string::npos ? "" : rest.substr(sp + 1).c_str());
      fputs(buf, stdout);
    }
    fflush(stdout);
  }
}
