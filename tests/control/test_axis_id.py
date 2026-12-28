"""合成独立双频轨迹，使用解析导数生成力矩。"""
import argparse
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import fit_world_yaw as fit


def records(freq):
    i = np.arange(2500)
    t = .004*i
    ms = (i*4 + 2**32 - 500) % 2**32
    w = 2*np.pi*freq
    angle = .17*np.sin(w*t) + .035*np.cos(2.3*w*t)
    def speed(t):
        return .17*w*np.cos(w*t) - .035*2.3*w*np.sin(2.3*w*t)
    v = speed(t)
    a = -.17*w*w*np.sin(w*t) - .035*(2.3*w)**2*np.cos(2.3*w*t)
    friction = .035*v + .04*np.sign(v)
    yaw = (.0412074*a + friction)/(.741*3/16384)
    pitch = .021818*a + friction + .749*np.cos(angle) - .157*np.sin(angle)
    ref = speed(t+.032)
    return np.rint(np.column_stack((i, ms, ms, i*0, ms, ms, ms, i*0+1, i*0+1,
        yaw, yaw, (1+pitch/6)*32767.5, (1+v/50)*32767.5, v*1e6, v*1e6,
        ref*1e6, -v*1e6, -ref*1e6, -angle*1e6, np.cos(angle)*1e6))).astype(np.int64)


class Identification(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.a, self.b = (Path(tmp.name)/n for n in ("train", "test"))
        self.args = argparse.Namespace(axis="both", training=self.a, validation=self.b,
                                       yaw_amp_per_count=3/16384, pitch_full_scale_nm=6)
        self.data = records(1)
        self.write(self.a, self.data)
        self.write(self.b, records(1.35))

    def write(self, path, rows):
        np.savetxt(path, rows, fmt="ID1,"+",".join(["%d"]*20))

    def test_recovery(self):
        report = fit.fit_axes(self.args)
        for axis, j in (("yaw", .0412074), ("pitch", .021818)):
            r = report[axis]
            self.assertAlmostEqual(r["inertia_kg_m2"], j, delta=.0002)
            self.assertAlmostEqual(r["coulomb_nm"], .04, delta=.001)
            self.assertAlmostEqual(r["viscous_nm_s_rad"], .035, delta=.001)
            self.assertEqual(r["validation"]["rate_lag_ms"], 32)
            self.assertLess(r["validation"]["relative_rms"], .01)
        self.assertAlmostEqual(report["pitch"]["gravity_cos_nm"], .749, delta=.002)
        self.assertAlmostEqual(report["pitch"]["gravity_sin_nm"], .157, delta=.005)

    def test_faults(self):
        for key in ("seq", "imu", "epoch", "ms", "torque"):
            bad = self.data.copy()
            bad[101, fit.FIELDS.index(key)] += 70000
            self.write(self.a, bad)
            with self.assertRaises(ValueError):
                fit.trace(self.a)
        for suffix in ("ID1,1,2", "ID1,1,2ID1,2,3", "nan", "inf"):
            self.write(self.a, self.data)
            with self.a.open("a") as f:
                f.write(suffix)
            with self.assertRaises(ValueError):
                fit.trace(self.a)

    def test_legacy_voltage_csv(self):
        t = np.arange(1000)*.004
        rate = np.sin(6*t)
        voltage = 600*np.cos(6*t) + 200*rate
        one = np.ones_like(t)
        np.savetxt(self.a, np.column_stack((np.arange(len(t))*4, rate*1000, rate*1000,
                   voltage, one, one, 0*one)), delimiter=",", comments="",
                   header="imu_ms,rate_mrad_s,joint_rate_mrad_s,voltage,pose_valid,tx_ok,limited")
        x, y = fit.load(self.a, 15000)
        coef = fit.identify(x, y)
        np.testing.assert_allclose(coef, [100, 200], rtol=.002)
        self.assertLess(fit.validate(coef, x, y)["relative_rms"], .01)

    def test_independent_validation(self):
        bad = records(1.35)
        bad[:, fit.FIELDS.index("current")] *= -1
        self.write(self.b, bad)
        with self.assertRaisesRegex(ValueError, "validation error"):
            fit.fit_axes(self.args)

    def test_rejections(self):
        for key, value in (("yaw_ok", 0), ("pitch_ok", 0), ("pitch_rx", 0),
                           ("cmd", 15000), ("torque", 65535), ("current", 0)):
            bad = self.data.copy()
            bad[:,fit.FIELDS.index(key)] = value
            self.write(self.a, bad)
            with self.assertRaises(ValueError):
                fit.fit_axes(self.args)
        self.write(self.a, self.data)
        self.write(self.b, self.data)
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            fit.fit_axes(self.args)
        self.write(self.b, records(1.35))
        for scale in (None, 0, np.nan, np.inf):
            self.args.yaw_amp_per_count = scale
            with self.assertRaises(ValueError):
                fit.fit_axes(self.args)


if __name__ == "__main__":
    unittest.main()
