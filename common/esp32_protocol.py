"""
esp32_protocol.py - the serial protocol between the Raspberry Pi and the ESP32-S3.
Pure Python; used by the bridge, the fake ESP32, the bench tool and the tests.
The C++ side of the same protocol is firmware/neptune_esp32/protocol.h - keep both in step.

FRAME (one line of text, easy to read in a serial monitor):

    $<type>,<field>,<field>,...*<checksum>\\n

  checksum = XOR of every byte between '$' and '*', written as 2 UPPERCASE hex digits.
  A line with a wrong checksum, wrong field count or a value out of range is IGNORED.
  Longest line: 160 characters.

PI -> ESP32
  $CMD,<seq>,<arm>,<t1>,...,<t8>,<servo>*CS      sent about 20 times per second
        seq    0-65535 counter (wraps)
        arm    1 = outputs allowed, 0 = all thrusters zero
        t1..t8 thruster demand in PERMILLE, -1000..1000  (1000 = 100 % forward)
        servo  payload servo angle 0-180
  $PING,<seq>*CS                                  ESP32 answers $PONG

ESP32 -> PI
  $BOOT,<firmware>,<protocol>*CS                  after every reset
  $TEL,<seq>,<ms>,<a0>,<a1>,<a2>,<a3>,<temp_c100>,<flags>,<bad>*CS      10 times per second
        seq        number of the last valid CMD (so the Pi can see commands arrive)
        ms         ESP32 uptime in milliseconds
        a0..a3     raw ADS1115 counts (signed 16 bit), channel meaning set in pi/calibration.json
        temp_c100  DS18B20 temperature in 1/100 degC, -32768 = no reading
        flags      bit0 armed, bit1 watchdog tripped, bit2 ADS1115 fault, bit3 DS18B20 fault,
                   bit4 PCA9685 fault
        bad        count of invalid lines received since boot
  $PONG,<seq>*CS
  $EVT,<code>,<text>*CS                           an event; text has no ',', '*' or '$'

SAFETY RULES the ESP32 must follow
  - after reset: disarmed, all thrusters zero
  - no valid CMD for 500 ms -> all thrusters zero, flag bit1 set (cleared by the next valid CMD)
  - arm = 0 -> all thrusters zero
"""

import re

PROTOCOL_VERSION = "1"
MAX_LINE = 160
N_THRUSTERS = 8

FLAG_ARMED = 1 << 0
FLAG_WATCHDOG = 1 << 1
FLAG_ADS_FAULT = 1 << 2
FLAG_TEMP_FAULT = 1 << 3
FLAG_PCA_FAULT = 1 << 4
TEMP_INVALID = -32768


class ProtocolError(ValueError):
    pass


def checksum(payload: str) -> int:
    c = 0
    for b in payload.encode("ascii"):
        c ^= b
    return c


def encode(*fields) -> bytes:
    payload = ",".join(str(f) for f in fields)
    if any(ch in payload for ch in "$*\n\r"):
        raise ProtocolError("illegal character in frame")
    if not payload.isascii():
        raise ProtocolError("frame must be ASCII")
    line = f"${payload}*{checksum(payload):02X}\n"
    if len(line) > MAX_LINE:
        raise ProtocolError("frame too long")
    return line.encode("ascii")


def decode(line) -> list:
    """Return the list of fields (first = type) or raise ProtocolError."""
    if isinstance(line, (bytes, bytearray)):
        try:
            line = bytes(line).decode("ascii")
        except UnicodeDecodeError:
            raise ProtocolError("not ASCII")
    line = line.rstrip("\r\n")            # only line endings, never spaces
    if not line.isascii():
        raise ProtocolError("not ASCII")
    if len(line) > MAX_LINE or len(line) < 6:
        raise ProtocolError("bad length")
    if line[0] != "$" or line[-3] != "*":
        raise ProtocolError("bad framing")
    payload, cs = line[1:-3], line[-2:]
    try:
        want = int(cs, 16)
    except ValueError:
        raise ProtocolError("bad checksum text")
    if cs != cs.upper() or want != checksum(payload):
        raise ProtocolError("checksum mismatch")
    return payload.split(",")


_INT_RE = re.compile(r"-?[0-9]+")          # no spaces, no '+', no underscores, ASCII digits only


def _int(s, lo, hi, name):
    if not _INT_RE.fullmatch(s):
        raise ProtocolError(f"{name} is not a plain integer")
    v = int(s)
    if not lo <= v <= hi:
        raise ProtocolError(f"{name} out of range")
    return v


# ---------------------------------------------------------------- Pi -> ESP32
def build_cmd(seq: int, arm: bool, permille, servo: int) -> bytes:
    if len(permille) != N_THRUSTERS:
        raise ProtocolError("need 8 thruster values")
    vals = [max(-1000, min(1000, int(round(v)))) for v in permille]
    return encode("CMD", seq & 0xFFFF, 1 if arm else 0, *vals, max(0, min(180, int(servo))))


def build_ping(seq: int) -> bytes:
    return encode("PING", seq & 0xFFFF)


def parse_cmd(fields) -> dict:
    if fields[0] != "CMD" or len(fields) != 3 + N_THRUSTERS + 1:
        raise ProtocolError("not a CMD frame")
    return {
        "seq": _int(fields[1], 0, 65535, "seq"),
        "arm": _int(fields[2], 0, 1, "arm"),
        "permille": [_int(f, -1000, 1000, "thruster") for f in fields[3:3 + N_THRUSTERS]],
        "servo": _int(fields[3 + N_THRUSTERS], 0, 180, "servo"),
    }


# ---------------------------------------------------------------- ESP32 -> Pi
def build_tel(seq, ms, adc, temp_c100, flags, bad) -> bytes:
    if len(adc) != 4:
        raise ProtocolError("need 4 ADC values")
    return encode("TEL", seq & 0xFFFF, int(ms) & 0xFFFFFFFF, *[int(a) for a in adc],
                  int(temp_c100), int(flags), int(bad) & 0xFFFF)


def parse_tel(fields) -> dict:
    if fields[0] != "TEL" or len(fields) != 10:
        raise ProtocolError("not a TEL frame")
    return {
        "seq": _int(fields[1], 0, 65535, "seq"),
        "ms": _int(fields[2], 0, 0xFFFFFFFF, "ms"),
        "adc": [_int(f, -32768, 32767, "adc") for f in fields[3:7]],
        "temp_c": None if _int(fields[7], -32768, 32767, "temp") == TEMP_INVALID else int(fields[7]) / 100.0,
        "flags": _int(fields[8], 0, 255, "flags"),
        "bad": _int(fields[9], 0, 65535, "bad"),
    }


def build_boot(firmware: str) -> bytes:
    return encode("BOOT", firmware, PROTOCOL_VERSION)


def build_pong(seq) -> bytes:
    return encode("PONG", seq & 0xFFFF)


def build_evt(code: str, text: str) -> bytes:
    clean = "".join(c if c not in ",*$\r\n" else " " for c in text)[:80]
    return encode("EVT", code, clean)


def flags_text(flags: int) -> str:
    names = [(FLAG_ARMED, "armed"), (FLAG_WATCHDOG, "watchdog"), (FLAG_ADS_FAULT, "ADS1115 fault"),
             (FLAG_TEMP_FAULT, "DS18B20 fault"), (FLAG_PCA_FAULT, "PCA9685 fault")]
    return ", ".join(n for bit, n in names if flags & bit) or "none"
