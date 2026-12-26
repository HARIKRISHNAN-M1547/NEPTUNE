"""Tests for pi/calibration.py. Run from the repo root:  python tests/test_calibration.py"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "pi"))
import calibration as C  # noqa: E402

LSB = 187.5e-6


def counts(volts):
    return int(round(volts / LSB))


def near(a, b, tol=1e-6):
    return abs(a - b) <= tol


def test_counts_to_volts():
    c = C.Calibration()
    assert near(c.volts(5333), 5333 * 187.5e-6)
    assert near(c.volts(-100), -100 * 187.5e-6)


def test_depth_from_pressure_transducer():
    c = C.Calibration()
    adc = [0, 0, 0, counts(0.5)]
    assert abs(c.depth(adc)["depth_m"]) < 0.01                       # 0.5 V = surface
    adc = [0, 0, 0, counts(2.5)]
    d = c.depth(adc)
    assert abs(d["pressure_kpa"] - 100) < 0.1 and abs(d["depth_m"] - 100 / 9.81) < 0.01
    adc = [0, 0, 0, counts(4.5)]
    assert abs(c.depth(adc)["pressure_kpa"] - 200) < 0.1


def test_zero_offset_and_divider():
    c = C.Calibration()
    c.set_pressure_zero(0.53)
    assert abs(c.depth([0, 0, 0, counts(0.53)])["depth_m"]) < 0.01
    c2 = C.Calibration({"pressure": {"divider_ratio": 0.5}})        # sensor volts halved before the ADC
    assert abs(c2.depth([0, 0, 0, counts(1.25)])["pressure_kpa"] - 100) < 0.1


def test_ph_table_and_clamping():
    c = C.Calibration()
    for v, ph in [(2.11, 9.18), (2.50, 7.0), (3.04, 4.0)]:
        assert abs(c.water([counts(v), 0, 0, 0])["ph"] - ph) < 0.01
    assert abs(c.water([counts(2.77), 0, 0, 0])["ph"] - 5.5) < 0.02  # halfway between pH 7 and 4
    assert 0 <= c.water([counts(0.0), 0, 0, 0])["ph"] <= 14            # clamped, never beyond the table


def test_tds_formula_and_temperature_compensation():
    c = C.Calibration()
    w = c.water([0, counts(1.0), 0, 0], temp_c=25.0)
    assert abs(w["tds_ppm"] - (133.42 - 255.86 + 857.39) * 0.5) < 0.2    # 367.5 ppm at 1.0 V, 25 degC
    hot = c.water([0, counts(1.0), 0, 0], temp_c=35.0)["tds_ppm"]
    assert hot < w["tds_ppm"]                                            # warm water conducts more -> compensated down


def test_turbidity_table():
    c = C.Calibration()
    assert abs(c.water([0, 0, counts(4.0), 0])["turbidity_ntu"]) < 1
    assert abs(c.water([0, 0, counts(0.5), 0])["turbidity_ntu"] - 1000) < 1


def test_raw_counts_and_temperature_are_passed_through():
    w = C.Calibration().water([11, 22, 33, 44], temp_c=27.5)
    assert w["raw"] == {"ph": 11, "tds": 22, "turb": 33} and w["temp_c"] == 27.5
    assert "temp_c" not in C.Calibration().water([1, 2, 3, 4])


def test_uncalibrated_values_can_be_hidden():
    c = C.Calibration({"publish_uncalibrated": False})
    w = c.water([1, 2, 3, 4], 25.0)
    assert "ph" not in w and "tds_ppm" not in w and "turbidity_ntu" not in w and "raw" in w
    c = C.Calibration({"publish_uncalibrated": False, "ph": {"calibrated": True}})
    assert "ph" in c.water([1, 2, 3, 4])
    assert set(C.Calibration().uncalibrated()) == {"pressure", "ph", "tds", "turbidity"}


def test_missing_keys_use_defaults_and_bad_table_is_refused():
    c = C.Calibration({"ph": {"points": [[2.0, 8.0], [3.0, 5.0]]}})
    assert c.cfg["tds"]["k"] == 0.5 and c.cfg["ph"]["points"][0][1] == 8.0
    try:
        C.interpolate([[1, 1]], 0.5)
    except ValueError:
        return
    raise AssertionError("single-point table accepted")


def test_shipped_json_loads():
    c = C.Calibration.from_file(Path(__file__).resolve().parent.parent / "pi" / "calibration.json")
    assert c.cfg["channels"]["pressure"] == 3 and c.cfg["ads_lsb_uv"] == 187.5


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t(); print("ok  ", t.__name__)
    print(f"\n{len(tests)} tests passed")
