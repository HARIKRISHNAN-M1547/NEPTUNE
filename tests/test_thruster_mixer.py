"""
Tests for common/thruster_mixer.py - pure Python, no extra packages.
Run from the repository root:   python tests/test_thruster_mixer.py     (or: pytest tests)
"""
import copy
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
import thruster_mixer as tm  # noqa: E402


def test_all_six_directions_controllable():
    m = tm.Mixer()
    assert m.n == 8
    assert m.min_pivot > 1e-6


def test_every_command_gives_exactly_the_wanted_push_or_turn():
    assert tm.Mixer().check_reproduces() < 1e-9


def test_no_thruster_exceeds_100_percent():
    m = tm.Mixer()
    for cmd in tm.COMMAND_WRENCH:
        out = m.outputs(cmd, 100)
        assert len(out) == 8
        assert max(abs(v) for v in out.values()) <= 100.0 + 1e-9, cmd


def test_power_scales_linearly_and_stop_is_zero():
    m = tm.Mixer()
    assert abs(m.outputs("FORWARD", 40)["t1"] - 40) < 1e-9
    assert all(v == 0 for v in m.outputs("STOP", 100).values())
    assert all(v == 0 for v in m.outputs("NOT_A_COMMAND", 100).values())


def test_opposite_commands_give_opposite_outputs():
    m = tm.Mixer()
    pairs = [("FORWARD", "BACKWARD"), ("SWAY_LEFT", "SWAY_RIGHT"), ("ASCEND", "DESCEND"),
             ("ROLL_LEFT", "ROLL_RIGHT"), ("PITCH_UP", "PITCH_DOWN"), ("LEFT", "RIGHT")]
    for a, b in pairs:
        oa, ob = m.outputs(a, 70), m.outputs(b, 70)
        assert all(abs(oa[k] + ob[k]) < 1e-9 for k in oa), (a, b)


def test_known_patterns():
    m = tm.Mixer()
    f = m.outputs("FORWARD", 100)
    assert [round(f[f"t{i}"]) for i in range(1, 5)] == [100, 100, 100, 100]      # all horizontal forward
    assert all(abs(f[f"t{i}"]) < 1e-9 for i in range(5, 9))                      # vertical idle
    a = m.outputs("ASCEND", 100)
    assert [round(a[f"t{i}"]) for i in range(5, 9)] == [100, 100, 100, 100]      # all vertical up
    p = m.outputs("PITCH_UP", 100)
    assert round(p["t5"]) == round(p["t6"]) == 100 and round(p["t7"]) == round(p["t8"]) == -100  # nose up
    r = m.outputs("ROLL_RIGHT", 100)
    assert round(r["t5"]) == 100 and round(r["t6"]) == -100                      # left side up = roll right


def test_sign_flag_reverses_one_thruster_only():
    g = copy.deepcopy(tm.DEFAULT_GEOMETRY)
    g[0]["sign"] = -1
    m = tm.Mixer(g)
    out = m.outputs("FORWARD", 100)
    assert round(out["t1"]) == -100 and round(out["t2"]) == 100


def test_broken_layout_is_detected():
    g = copy.deepcopy(tm.DEFAULT_GEOMETRY)
    for t in g:                         # all thrusters pointing the same way: cannot control 6 directions
        t["dir"] = [1.0, 0.0, 0.0]
    try:
        tm.Mixer(g)
    except ZeroDivisionError:
        return
    raise AssertionError("a layout that cannot control all directions was accepted")


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print("ok  ", t.__name__)
    print(f"\n{len(tests)} tests passed")
