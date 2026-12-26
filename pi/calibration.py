"""
calibration.py - raw ADS1115 counts + DS18B20 temperature -> depth, pressure and water quality.

Everything is configured in pi/calibration.json. Values marked "calibrated": false are
PLACEHOLDERS: they show that the wiring works, they are NOT measurements.

  ADS1115      counts * ads_lsb_uv (187.5 uV at gain 2/3, i.e. +-6.144 V full scale)  -> volts
  pressure     0.2 MPa gauge transducer, 0.5-4.5 V = 0-200 kPa (about 0-20 m of fresh water).
               zero_volts = reading in AIR at the surface (calibrate it: sensors differ).
               divider_ratio = 1.0 when the sensor output goes straight to the ADS1115.
  pH           piecewise-linear table  volts -> pH  (measure 2-3 buffer solutions)
  TDS          vendor cubic formula (DFRobot Gravity analog TDS, from the vendor's example
               code - verify it against a standard solution), temperature compensated
  turbidity    piecewise-linear table  volts -> NTU  (measure known samples)
"""
import json
from copy import deepcopy
from pathlib import Path

DEFAULTS = {
    "publish_uncalibrated": True,
    "ads_lsb_uv": 187.5,
    "channels": {"ph": 0, "tds": 1, "turbidity": 2, "pressure": 3},
    "pressure": {"calibrated": False, "v_min": 0.5, "v_max": 4.5, "full_scale_kpa": 200.0,
                 "zero_volts": 0.5, "divider_ratio": 1.0, "kpa_per_m": 9.81},
    "ph": {"calibrated": False, "points": [[2.11, 9.18], [2.50, 7.00], [3.04, 4.00]]},
    "tds": {"calibrated": False, "temp_coeff": 0.02, "k": 0.5},
    "turbidity": {"calibrated": False, "points": [[0.5, 1000.0], [4.0, 0.0]]},
}


def _merge(base, extra):
    out = deepcopy(base)
    for k, v in extra.items():
        if k.startswith("_"):
            continue
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def interpolate(points, x):
    """Piecewise-linear table, clamped to its end values. points = [[x, y], ...]."""
    pts = sorted((float(a), float(b)) for a, b in points)
    if len(pts) < 2:
        raise ValueError("a calibration table needs at least 2 points")
    if x <= pts[0][0]:
        return pts[0][1]
    if x >= pts[-1][0]:
        return pts[-1][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1:
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)


class Calibration:
    def __init__(self, cfg=None):
        self.cfg = _merge(DEFAULTS, cfg or {})

    @classmethod
    def from_file(cls, path=None):
        p = Path(path) if path else Path(__file__).resolve().parent / "calibration.json"
        return cls(json.loads(p.read_text()) if p.exists() else {})

    # ------------------------------------------------------------------
    def volts(self, counts: int) -> float:
        return counts * self.cfg["ads_lsb_uv"] * 1e-6

    def uncalibrated(self):
        return [name for name in ("pressure", "ph", "tds", "turbidity") if not self.cfg[name].get("calibrated")]

    def set_pressure_zero(self, volts: float):
        """Call with the sensor voltage measured in air at the surface."""
        self.cfg["pressure"]["zero_volts"] = float(volts)

    def pressure_volts(self, adc) -> float:
        v = self.volts(adc[self.cfg["channels"]["pressure"]])
        return v / self.cfg["pressure"]["divider_ratio"]

    def depth(self, adc) -> dict:
        c = self.cfg["pressure"]
        v = self.pressure_volts(adc)
        kpa = (v - c["zero_volts"]) / (c["v_max"] - c["v_min"]) * c["full_scale_kpa"]
        return {"depth_m": kpa / c["kpa_per_m"], "pressure_kpa": kpa, "volts": v}

    def water(self, adc, temp_c=None) -> dict:
        ch = self.cfg["channels"]
        v_ph, v_tds, v_turb = (self.volts(adc[ch[k]]) for k in ("ph", "tds", "turbidity"))
        out = {"raw": {"ph": adc[ch["ph"]], "tds": adc[ch["tds"]], "turb": adc[ch["turbidity"]]}}
        if temp_c is not None:
            out["temp_c"] = temp_c
        pub = self.cfg["publish_uncalibrated"]
        if self.cfg["ph"]["calibrated"] or pub:
            out["ph"] = max(0.0, min(14.0, interpolate(self.cfg["ph"]["points"], v_ph)))
        if self.cfg["tds"]["calibrated"] or pub:
            t = 25.0 if temp_c is None else temp_c
            vc = v_tds / (1.0 + self.cfg["tds"]["temp_coeff"] * (t - 25.0))
            out["tds_ppm"] = max(0.0, (133.42 * vc ** 3 - 255.86 * vc ** 2 + 857.39 * vc) * self.cfg["tds"]["k"])
        if self.cfg["turbidity"]["calibrated"] or pub:
            out["turbidity_ntu"] = max(0.0, interpolate(self.cfg["turbidity"]["points"], v_turb))
        return out

    def convert(self, adc, temp_c=None) -> dict:
        """adc = 4 raw counts -> {"depth": {...}, "water": {...}} (telemetry groups)."""
        return {"depth": self.depth(adc), "water": self.water(adc, temp_c)}
