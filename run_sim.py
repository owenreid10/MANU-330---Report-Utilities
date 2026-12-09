"""Open-loop simulation of the Appendix X filter chain with synthetic IMU data.

Sensor model (body frame, x forward, z up, 100 Hz):
  accelerometer = specific force = vehicle acceleration + gravity reaction,
                  rotated into the tilted body frame, plus noise and bias
  gyroscope     = true body rate + constant bias + noise
Pitch-only motion (rotation about y) is used for the tilt cases.
"""
import json
import os
import math
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import firmware_filter as ff

G = ff.G
DT = 0.01

BENCH = dict(acc_sd=0.03, gyr_sd=0.05)   # MPU-6050 at rest, behind ~44 Hz DLPF
DRIVE = dict(acc_sd=0.30, gyr_sd=2.0)    # motor and road vibration (assumed)


def imu(theta_deg, rate_dps, a_fwd, noise, gbias=(0, 0, 0), rng=None):
    th = math.radians(theta_deg)
    # specific force in body frame for pitch theta and forward accel a_fwd
    fx = a_fwd * math.cos(th) - G * math.sin(th)
    fz = a_fwd * math.sin(th) + G * math.cos(th)
    acc = (fx + rng.gauss(0, noise["acc_sd"]),
           rng.gauss(0, noise["acc_sd"]),
           fz + rng.gauss(0, noise["acc_sd"]))
    gyr = (gbias[0] + rng.gauss(0, noise["gyr_sd"]),
           rate_dps + gbias[1] + rng.gauss(0, noise["gyr_sd"]),
           gbias[2] + rng.gauss(0, noise["gyr_sd"]))
    gyr = tuple(max(-2000.0, min(2000.0, g)) for g in gyr)   # +/-2000 deg/s range
    return acc, gyr


def displayed(lin_x):
    v = abs(lin_x)
    return 0.0 if v < ff.DEADBAND_MS2 else v


def run(profile, n, noise, seed, gbias=(0, 0, 0)):
    """profile(i) -> (theta_deg, rate_dps, a_fwd). Calibrated level and still,
    with the gyro bias unknown to calibration."""
    rng = random.Random(seed)
    p = ff.Processor(([0.0, 0.0, G], [0.0, 0.0, 0.0]))
    out = []
    for i in range(n):
        th, rate, a = profile(i)
        acc, gyr = imu(th, rate, a, noise, gbias, rng)
        lin, still = p.step(acc, gyr, DT)
        out.append(dict(t=i * DT, theta=th, a_true=a, a_est=lin[0], shown=displayed(lin[0]),
                        tilt_est=p.ekf.tilt_deg(), still=still, rec=p.ekf.recovering,
                        bias=p.ekf.bias_dps()))
    return out


def tilt_profile(peak, rate, hold_s):
    # level 0.5 s, tilt up, hold, tilt down, level 2 s
    t_up = peak / rate
    seg = [0.5, t_up, hold_s, t_up, 2.0]
    edges = [sum(seg[:k + 1]) for k in range(len(seg))]
    n = int(round(edges[-1] / DT))

    def f(i):
        t = i * DT
        if t < edges[0]:
            return 0.0, 0.0, 0.0
        if t < edges[1]:
            return rate * (t - edges[0]), rate, 0.0
        if t < edges[2]:
            return peak, 0.0, 0.0
        if t < edges[3]:
            return peak - rate * (t - edges[2]), -rate, 0.0
        return 0.0, 0.0, 0.0
    return f, n


def burst_profile(a, start_s, dur_s, total_s):
    n = int(round(total_s / DT))

    def f(i):
        t = i * DT
        return 0.0, 0.0, (a if start_s <= t < start_s + dur_s else 0.0)
    return f, n


def drive_profile(total_s=90.0, seed=7):
    """Repeating drive pattern: accelerate, cruise, brake, stop, with gentle
    pitch changes (ramps) between. Accel pulses 0.5-2 s, 1-4 m/s^2."""
    rng = random.Random(seed)
    events = []
    t = 1.0
    while t < total_s - 4:
        a = rng.uniform(1.0, 4.0)
        d = rng.uniform(0.5, 2.0)
        events.append((t, t + d, a))            # accelerate
        t += d + rng.uniform(1.0, 3.0)          # cruise
        b = rng.uniform(1.0, 4.0)
        d = rng.uniform(0.5, 1.5)
        events.append((t, t + d, -b))           # brake
        t += d + rng.uniform(1.0, 3.0)          # stop / roll
    ramps = []                                   # (start, duration, peak deg)
    t = 5.0
    while t < total_s - 6:
        ramps.append((t, 3.0, rng.uniform(-8.0, 8.0)))
        t += rng.uniform(10.0, 18.0)
    n = int(round(total_s / DT))

    def f(i):
        tt = i * DT
        a = 0.0
        for s, e, v in events:
            if s <= tt < e:
                a = v
        th = 0.0
        rate = 0.0
        for s, d, pk in ramps:              # half-sine pitch bump
            if s <= tt < s + d:
                ph = math.pi * (tt - s) / d
                th = pk * math.sin(ph)
                rate = pk * math.cos(ph) * math.pi / d
        return th, rate, a
    return f, n


def summary():
    res = {}
    # 1. slow 20 deg tilt, bench noise
    f, n = tilt_profile(20.0, 20.0, 2.0)
    r = run(f, n, BENCH, 1)
    res["tilt20"] = dict(max_false=max(abs(x["a_est"]) for x in r),
                         max_shown=max(x["shown"] for x in r),
                         tilt_est_peak=max(x["tilt_est"] for x in r),
                         uncomp=G * math.sin(math.radians(20)))
    res["tilt20_trace"] = r
    # 2. fast 90 deg flip at 450 deg/s, held 3 s
    f, n = tilt_profile(90.0, 450.0, 3.0)
    r = run(f, n, BENCH, 2)
    hold = [x for x in r if 1.0 <= x["t"] <= 3.6]
    res["flip90"] = dict(max_false=max(abs(x["a_est"]) for x in r),
                         t_over_deadband=sum(DT for x in r if x["shown"] > 0),
                         tilt_est_hold_end=hold[-1]["tilt_est"])
    # 3. 3 m/s^2 for 2 s with vibration
    f, n = burst_profile(3.0, 0.5, 2.0, 4.0)
    r = run(f, n, DRIVE, 3)
    at = lambda tt: min(r, key=lambda x: abs(x["t"] - tt))["a_est"]
    res["burst3"] = dict(at_0p5=at(1.0), at_1=at(1.5), at_2=at(2.49), after=at(3.5))
    res["burst3_trace"] = r
    # 3b. same burst as braking
    f, n = burst_profile(-3.0, 0.5, 2.0, 4.0)
    r = run(f, n, DRIVE, 3)
    at = lambda tt: min(r, key=lambda x: abs(x["t"] - tt))["a_est"]
    res["brake3"] = dict(at_1=at(1.5), at_2=at(2.49))
    # 4. sustained 3 m/s^2 for 6 s (plausibility limit 3 s)
    f, n = burst_profile(3.0, 0.5, 6.0, 9.0)
    r = run(f, n, DRIVE, 4)
    at = lambda tt: min(r, key=lambda x: abs(x["t"] - tt))["a_est"]
    rec_t = next((x["t"] for x in r if x["rec"]), None)
    res["sustained"] = dict(at_2=at(2.5), at_3=at(3.5), at_4=at(4.5), at_6=at(6.49),
                            recover_start=rec_t)
    # 5. 90 s drive, gyro bias unknown to calibration, 10 seeds
    gb = (0.5, -0.4, 0.3)
    rows = []
    for seed in range(10):
        f, n = drive_profile(90.0, seed + 100)
        r = run(f, n, DRIVE, seed + 200, gbias=gb)
        err = [x["a_est"] - x["a_true"] for x in r]
        rms = math.sqrt(sum(e * e for e in err) / len(err))
        mx = max(abs(e) for e in err)
        quiet = [abs(x["a_est"]) for x in r if x["a_true"] == 0.0 and abs(x["theta"]) < 0.5]
        fl = sum(1 for x in r if x["a_true"] == 0 and x["shown"] > 0) / max(1, sum(1 for x in r if x["a_true"] == 0))
        rows.append(dict(rms=rms, max=mx, bias_end=r[-1]["bias"][1],
                         quiet_p95=sorted(quiet)[int(0.95 * len(quiet))], false_frac=fl))
        if seed == 0:
            res["drive_trace"] = r
    res["drive"] = rows
    # same 90 s drive, no gyro bias (reference)
    rows0 = []
    for seed in range(10):
        f, n = drive_profile(90.0, seed + 100)
        r = run(f, n, DRIVE, seed + 200)
        err = [x["a_est"] - x["a_true"] for x in r]
        rows0.append(math.sqrt(sum(e * e for e in err) / len(err)))
    res["drive_nobias_rms"] = rows0
    return res


if __name__ == "__main__":
    res = summary()
    traces = {k: res.pop(k) for k in list(res) if k.endswith("_trace")}
    print(json.dumps(res, indent=1, default=lambda v: round(v, 3)))
    json.dump(traces, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces.json"), "w"))
