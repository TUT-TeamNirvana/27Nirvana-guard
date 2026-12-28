"""Fit ID1 RTT feedback with --axis yaw/pitch/both (see axis_id.md).
Legacy voltage CSV uses --voltage-limit. Requires NumPy.

Model (same terms as QDU-Robomaster/Gimbal Solve, in voltage units):
  voltage ≈ j_yaw * world_accel + yaw_k * joint_rate

PID residual is treated as noise for a first-pass inertia/damping fit.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load(path, voltage_limit):
    with Path(path).open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    if len(rows) < 200:
        raise ValueError("At least 200 measured rows are required")

    def column(name):
        return np.array([float(row[name]) for row in rows])

    raw_time = column("imu_ms").astype(np.uint32)
    delta = np.diff(raw_time).astype(np.uint32).astype(float) * 0.001
    if np.any(delta <= 0) or np.any(delta > 0.03):
        raise ValueError("Repeated/old IMU samples or gaps >30ms: record a continuous trace")
    t = np.r_[0, np.cumsum(delta)]
    rate = column("rate_mrad_s") * 0.001
    smooth = np.convolve(rate, np.ones(5) / 5, mode="same")
    acceleration = np.gradient(smooth, t)
    joint_rate = column("joint_rate_mrad_s") * 0.001
    voltage = column("voltage")
    good = (
        (column("pose_valid") == 1)
        & (column("tx_ok") == 1)
        & (column("limited") == 0)
        & (np.abs(voltage) < voltage_limit * 0.95)
        & (np.abs(joint_rate) > 0.05)
    )
    good[:5] = False
    good[-5:] = False
    features = np.column_stack((acceleration, joint_rate))
    if not np.all(np.isfinite(features)) or not np.all(np.isfinite(voltage)):
        raise ValueError("Non-finite measurement")
    x, y = features[good], voltage[good]
    if len(y) < 150 or min(np.sum(x[:, 1] > 0), np.sum(x[:, 1] < 0)) < 30:
        raise ValueError("Need unsaturated positive AND negative motion")
    if min(np.sum(x[:, 0] > 0.2), np.sum(x[:, 0] < -0.2)) < 20:
        raise ValueError("Need acceleration AND deceleration excitation")
    return x, y


def identify(x, y):
    condition = float(np.linalg.cond(x))
    coefficients, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
    if rank != x.shape[1] or condition > 1e5:
        raise ValueError("Insufficient independent excitation for axis model")
    if coefficients[0] <= 0:
        raise ValueError("Nonphysical inertia coefficient: check direction, axes and excitation")
    return coefficients


def validate(coefficients, x, y, torque=False):
    rms = float(np.sqrt(np.mean((x @ coefficients - y) ** 2)))
    relative_rms = rms / max(float(np.sqrt(np.mean(y**2))), 1e-9 if torque else 1)
    if not np.isfinite(relative_rms) or relative_rms > 0.20:
        raise ValueError(
            f"FF model validation error {relative_rms:.1%} >20%; cannot enable this model"
        )
    return {"rms_nm" if torque else "rms_voltage_units": rms, "relative_rms": relative_rms}


# ID1 独占 RTT 2。使用 CAN 接收时间对齐 IMU，不把发送指令当作实测力矩。
FIELDS = ("seq ms imu epoch yaw_rx pitch_rx pitch_tx yaw_ok pitch_ok cmd current "
          "torque velocity yr yjoint yref pr pref pitch gravity").split()


def trace(path):
    with open(path, newline="", encoding="ascii") as f:
        rows = list(csv.reader(f))
    if len(rows) < 200 or any(len(r) != len(FIELDS)+1 or r[0] != "ID1" for r in rows):
        raise ValueError("Need >=200 complete ID1 records from RTT channel 2")
    data = np.array([[int(v) for v in r[1:]] for r in rows], dtype=np.int64)
    if np.any((data < -2**31) | (data > 2**32-1)) or np.any(data[:, :7] < 0):
        raise ValueError("Invalid timestamp or field")
    d = dict(zip(FIELDS, data.T))
    for key, lo, hi in (("yaw_ok", 0, 1), ("pitch_ok", 0, 1), ("cmd", -16384, 16384),
                        ("current", -32768, 32767), ("torque", 0, 65535),
                        ("velocity", 0, 65535), ("gravity", -1000001, 1000001)):
        if np.any((d[key] < lo) | (d[key] > hi)):
            raise ValueError("Invalid " + key)
    if np.any(np.diff(d["epoch"])) or np.any(np.diff(d["seq"]) % 2**32 != 1):
        raise ValueError("IMU reset or lost RTT rows")
    for key in ("ms", "imu"):
        delta = np.diff(d[key]) % 2**32
        if np.any((delta < 1) | (delta > 10)):
            raise ValueError("Repeated timestamp or gap >10ms")
    d["time"] = np.r_[0, np.cumsum(np.diff(d["ms"]) % 2**32)] * .001
    return d


def age(d, key):
    return ((d["ms"] - d[key] + 2**31) % 2**32 - 2**31)


def axis_data(d, axis, scale):
    if scale is None or not np.isfinite(scale) or scale <= 0:
        raise ValueError("Confirm positive feedback scale for " + axis)
    pitch = axis == "pitch"
    stamp = axis + "_rx"
    fresh = (np.abs(age(d, stamp)) <= 6) & (np.abs(age(d, "imu")) <= 6)
    delta = np.diff(d[stamp]) % 2**32
    fresh[1:] &= (delta > 0) & (delta <= 10)
    good = (d[axis + "_ok"] == 1) & fresh
    if pitch:
        # 电机正向抬头，IMU 正向低头。力矩和关节速度均保留抬头为正。
        rate, ref = -d["pr"]*1e-6, -d["pref"]*1e-6
        velocity = (d["velocity"]/32767.5 - 1)*50
        torque = (d["torque"]/32767.5 - 1)*scale
        good &= (np.abs(age(d, "pitch_tx")) <= 4) & (np.abs(torque) < .95*scale)
    else:
        rate, ref = d["yr"]*1e-6, d["yref"]*1e-6
        velocity = d["yjoint"]*1e-6
        torque = d["current"]*scale*.741
        good &= (np.abs(d["cmd"]) < .95*15000) & (np.abs(d["current"]*scale) < 2.85)
    t = d["time"] - .001*age(d, "imu")
    rx = d["time"] - .001*age(d, stamp)
    # 将 IMU 导数对齐至反馈到达时刻，避免跨越失效窗口差分。
    smooth = np.convolve(rate, np.ones(5)/5, mode="same")
    acc = np.interp(rx, t, np.gradient(smooth, t))
    features = [acc, velocity, np.sign(velocity)]
    if pitch:
        features += [np.interp(rx, t, d["gravity"]*1e-6),
                     np.interp(rx, t, np.sin(d["pitch"]*1e-6))]
    good = np.convolve(good.astype(int), np.ones(13), mode="same") == 13
    keep = good & (np.abs(velocity) > .05)
    x, y = np.column_stack(features)[keep], torque[keep]
    if not np.all(np.isfinite(y)):
        raise ValueError("Invalid torque conversion")
    if len(y) < 150 or any(min(sum(v > bound), sum(v < -bound)) < 30
                           for v, bound in ((x[:, 0], .2), (x[:, 1], .05))):
        raise ValueError(axis + ": insufficient valid bidirectional excitation")
    # 固定比较窗口，正值表示实测速率落后控制器参考，边界峰值视为不可判定。
    window = good & (t > .16) & (t < t[-1]-.16)
    if window.sum() < 100 or np.std(ref[good]) < .01:
        raise ValueError(axis + ": insufficient tracking reference")
    lags = np.arange(-150, 151, 1)
    errors = []
    for lag in lags:
        at = t[window] - lag*.001
        ok = np.interp(at, d["time"], good.astype(float)) >= .999
        err = np.interp(at, d["time"], ref) - rate[window]
        errors.append(np.mean(err[ok]**2) if ok.sum() >= .9*len(err) else np.inf)
    best = int(np.argmin(errors))
    lag = int(lags[best]) if 0 < best < len(lags)-1 and np.isfinite(errors[best]) else None
    return x, y, {"used": len(y), "total": len(t), "rate_lag_ms": lag,
                  "rate_rms_rad_s": float(np.sqrt(np.mean((ref[good]-rate[good])**2)))}


def fit_axes(args):
    train, test = trace(args.training), trace(args.validation)
    report = {"calibrated": False}
    for axis in (("yaw", "pitch") if args.axis == "both" else (args.axis,)):
        scale = args.yaw_amp_per_count if axis == "yaw" else args.pitch_full_scale_nm
        x, y, a = axis_data(train, axis, scale)
        xv, yv, b = axis_data(test, axis, scale)
        if np.array_equal(x, xv) and np.array_equal(y, yv):
            raise ValueError("Duplicate measurement data")
        coef = identify(x, y)
        if np.linalg.cond(xv) > 1e5:
            raise ValueError("Poor validation excitation")
        names = ["inertia_kg_m2", "viscous_nm_s_rad", "coulomb_nm"]
        if axis == "pitch":
            names += ["gravity_cos_nm", "gravity_sin_nm"]
        if min(coef[1:3]) < 0 or (axis == "pitch" and coef[3] <= 0):
            raise ValueError(axis + ": nonphysical friction or gravity")
        a.update(validate(coef, x, y, torque=True))
        b.update(validate(coef, xv, yv, torque=True))
        report[axis] = dict(zip(names, coef.tolist()), training=a, validation=b)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("training")
    parser.add_argument("validation", help="Independent physical experiment, not the training trace")
    parser.add_argument("--voltage-limit", type=float)
    parser.add_argument("--axis", choices=("yaw", "pitch", "both"))
    parser.add_argument("--yaw-amp-per-count", type=float)
    parser.add_argument("--pitch-full-scale-nm", type=float)
    args = parser.parse_args()
    if Path(args.training).resolve() == Path(args.validation).resolve():
        raise ValueError("Training and validation must be independent traces")
    if args.axis:
        if args.voltage_limit is not None:
            parser.error("Voltage input and ID1 feedback are mutually exclusive")
        print(json.dumps(fit_axes(args), indent=2, allow_nan=False))
        return
    if args.voltage_limit is None or not np.isfinite(args.voltage_limit) or args.voltage_limit <= 0:
        raise ValueError("Invalid voltage limit")
    x, y = load(args.training, args.voltage_limit)
    coefficients = identify(x, y)
    report = {
        "j_yaw": float(coefficients[0]),
        "yaw_k": float(coefficients[1]),
        "training": validate(coefficients, x, y),
    }
    xv, yv = load(args.validation, args.voltage_limit)
    report["independent_validation"] = validate(coefficients, xv, yv)
    report["calibrated"] = False  # PID gains still require measurement.
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
