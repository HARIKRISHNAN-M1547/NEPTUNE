"""Tests for pi/imu_wit.py. Run from the repo root:  python tests/test_imu_wit.py"""
import random
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "pi"))
import imu_wit as W  # noqa: E402


def test_angle_acc_gyro_scaling():
    p = W.WitParser()
    u = p.feed(W.make_frame(0x53, 16384, -8192, 32767))[0]               # 90, -45, ~180 degrees
    assert abs(u["roll"] - 90) < 1e-6 and abs(u["pitch"] + 45) < 1e-6 and abs(u["yaw"] - 179.9945) < 1e-3
    u = p.feed(W.make_frame(0x51, 2048, 0, -2048))[0]                    # 1 g, 0, -1 g
    assert abs(u["ax"] - 1) < 1e-6 and u["ay"] == 0 and abs(u["az"] + 1) < 1e-6
    u = p.feed(W.make_frame(0x52, 1000, -1000, 0))[0]
    assert abs(u["gx"] - 1000 / 32768 * 2000) < 1e-6


def test_two_frames_in_one_chunk_and_split_frames():
    p = W.WitParser()
    data = W.make_frame(0x53, 100, 200, 300) + W.make_frame(0x52, 1, 2, 3)
    assert len(p.feed(data)) == 2
    out = []
    for i in range(0, len(data), 3):                                      # arrives 3 bytes at a time
        out += p.feed(data[i:i + 3])
    assert len(out) == 2 and out[0]["roll"] == 100 / 32768 * 180


def test_bad_checksum_is_dropped_and_parser_resyncs():
    p = W.WitParser()
    good = W.make_frame(0x53, 500, 600, 700)
    broken = bytearray(good); broken[4] ^= 0xFF
    out = p.feed(bytes(broken) + good)
    assert len(out) == 1 and abs(out[0]["roll"] - 500 / 32768 * 180) < 1e-9 and p.bad >= 1


def test_garbage_and_false_headers():
    p = W.WitParser()
    rnd = random.Random(5)
    noise = bytes(rnd.randrange(256) for _ in range(2000)) + bytes([0x55, 0x55, 0x55])
    got = p.feed(noise + W.make_frame(0x53, 1, 2, 3))
    assert got and got[-1]["yaw"] == 3 / 32768 * 180                       # the real frame still comes out
    assert p.feed(b"") == []


def test_unknown_type_is_ignored():
    assert W.WitParser().feed(W.make_frame(0x99, 1, 2, 3)) == []


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t(); print("ok  ", t.__name__)
    print(f"\n{len(tests)} tests passed")
