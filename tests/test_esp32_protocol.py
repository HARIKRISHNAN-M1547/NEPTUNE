"""Tests for common/esp32_protocol.py. Run:  python tests/test_esp32_protocol.py"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
import esp32_protocol as P  # noqa: E402


def test_checksum_known_value():
    assert P.checksum("PING,7") == ord("P") ^ ord("I") ^ ord("N") ^ ord("G") ^ ord(",") ^ ord("7")
    assert P.encode("PING", 7).endswith(b"*%02X\n" % P.checksum("PING,7"))


def test_cmd_roundtrip_and_clamping():
    raw = P.build_cmd(70000, True, [1500, -1500, 0, 5, -5, 999, -999, 1], 200)
    cmd = P.parse_cmd(P.decode(raw))
    assert cmd["seq"] == 70000 & 0xFFFF
    assert cmd["arm"] == 1 and cmd["servo"] == 180
    assert cmd["permille"] == [1000, -1000, 0, 5, -5, 999, -999, 1]


def test_tel_roundtrip_and_invalid_temperature():
    raw = P.build_tel(5, 123456, [100, -2, 32767, -32768], 2512, P.FLAG_ARMED | P.FLAG_ADS_FAULT, 3)
    t = P.parse_tel(P.decode(raw))
    assert t["adc"] == [100, -2, 32767, -32768] and abs(t["temp_c"] - 25.12) < 1e-9
    assert t["flags"] == 5 and t["bad"] == 3 and t["ms"] == 123456
    t2 = P.parse_tel(P.decode(P.build_tel(0, 0, [0, 0, 0, 0], P.TEMP_INVALID, 0, 0)))
    assert t2["temp_c"] is None


def expect_error(fn):
    try:
        fn()
    except P.ProtocolError:
        return
    raise AssertionError("bad input was accepted")


def test_corruption_is_rejected():
    good = P.build_cmd(1, True, [0] * 8, 90)
    expect_error(lambda: P.decode(good.replace(b"CMD", b"CMX")))                    # payload changed
    expect_error(lambda: P.decode(good[:-3] + b"00\n"))                              # wrong checksum
    expect_error(lambda: P.decode(good[:-1].lower()))                                # lowercase hex / junk
    expect_error(lambda: P.decode(b"hello"))
    expect_error(lambda: P.decode(b"\xff\xfe\xfd\n"))
    expect_error(lambda: P.decode(b"$" + b"A" * 300 + b"*00\n"))
    expect_error(lambda: P.decode(b""))


def test_out_of_range_values_are_rejected():
    expect_error(lambda: P.parse_cmd(P.decode(P.encode("CMD", 1, 1, 1001, 0, 0, 0, 0, 0, 0, 0, 90))))
    expect_error(lambda: P.parse_cmd(P.decode(P.encode("CMD", 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 90))))
    expect_error(lambda: P.parse_cmd(P.decode(P.encode("CMD", 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 181))))
    expect_error(lambda: P.parse_cmd(P.decode(P.encode("CMD", 1, 1, 0, 0, 0))))     # too few fields
    expect_error(lambda: P.parse_cmd(P.decode(P.encode("CMD", "x", 1, 0, 0, 0, 0, 0, 0, 0, 0, 90))))


def test_sloppy_numbers_and_spaces_are_rejected():
    def frame(payload):
        return f"${payload}*{P.checksum(payload):02X}"
    base = "CMD,1,1,0,0,0,0,0,0,0,0,"
    for servo in ("90 ", " 90", "+90", "9_0", "9 0", "", "90,"):
        expect_error(lambda s=servo: P.parse_cmd(P.decode(frame(base + s))))
    assert P.parse_cmd(P.decode(frame(base + "90")))["servo"] == 90
    expect_error(lambda: P.decode("$CMD,1,1,0,0,0,0,0,0,0,0,\u0669\u0660*00"))     # non-ASCII digits
    expect_error(lambda: P.encode("EVT", "x", "caf\u00e9"))
    good = P.build_cmd(1, True, [0] * 8, 90).decode()
    expect_error(lambda: P.decode(" " + good))                       # leading space
    expect_error(lambda: P.decode(good.rstrip("\n") + " "))          # trailing space
    assert P.decode(good.rstrip("\n") + "\r\n")[0] == "CMD"         # CRLF is fine


def test_event_text_is_sanitised():
    f = P.decode(P.build_evt("ADS", "bad, value * here $ ok"))
    assert f[0] == "EVT" and f[1] == "ADS" and "," not in f[2]


def test_flags_text():
    assert P.flags_text(0) == "none" and "armed" in P.flags_text(1) and "watchdog" in P.flags_text(3)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t(); print("ok  ", t.__name__)
    print(f"\n{len(tests)} tests passed")
