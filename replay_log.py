"""
Analyse a CSV from imu_logger.py on a computer (Python 3, no extra packages).

  python replay_log.py static_01.csv

Prints, per axis, the sample mean (Eq. 19) and sample standard deviation (Eq. 20),
then replays the recording through the firmware's filter chain (firmware_filter.py,
copied from Appendix X) and writes <name>_filtered.csv with the filter output.
Calibration uses the first 2 s of the file, as the firmware does at start-up,
so keep the car still and level for the first 2 s of every recording.
"""
import csv
import math
import sys

import firmware_filter as ff

CAL_SAMPLES = 200


def stats(xs):
    n = len(xs)
    m = sum(xs) / n
    s = math.sqrt(sum((x - m) ** 2 for x in xs) / (n - 1))
    return m, s


def main(path):
    rows = [list(map(float, r)) for r in list(csv.reader(open(path)))[1:]]
    t = [r[0] / 1000 for r in rows]
    cols = ["ax", "ay", "az", "gx", "gy", "gz"]
    units = ["m/s^2"] * 3 + ["deg/s"] * 3
    print("%s: %d samples over %.1f s" % (path, len(rows), t[-1] - t[0]))
    print("axis   mean (Eq.19)    SD (Eq.20)")
    for i, (c, u) in enumerate(zip(cols, units)):
        m, s = stats([r[i + 1] for r in rows])
        print("%-4s %10.4f %12.4f  %s" % (c, m, s, u))

    cal = rows[:CAL_SAMPLES]
    acc0 = [sum(r[k] for r in cal) / len(cal) for k in (1, 2, 3)]
    gyr0 = [sum(r[k] for r in cal) / len(cal) for k in (4, 5, 6)]
    p = ff.Processor((acc0, gyr0))
    out = []
    prev = t[0]
    for ti, r in zip(t, rows):
        dt = min(max(ti - prev, 0.005), 0.03) if ti > prev else 0.01
        prev = ti
        lin, still = p.step(r[1:4], r[4:7], dt)
        out.append((ti, lin[0], lin[1], lin[2], int(still), p.ekf.tilt_deg(), int(p.ekf.recovering)))
    name = path.rsplit(".", 1)[0] + "_filtered.csv"
    with open(name, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_s", "lin_x", "lin_y", "lin_z", "still", "tilt_deg", "recovering"])
        wr.writerows([["%.3f" % v if isinstance(v, float) else v for v in o] for o in out])
    after = [o[1] for o in out[CAL_SAMPLES:]]
    shown = sum(1 for v in after if abs(v) >= ff.DEADBAND_MS2)
    print("filter output lin_x after calibration: max |a| = %.3f m/s^2, "
          "above deadband %.1f%% of the time" % (max(abs(v) for v in after), 100 * shown / len(after)))
    print("wrote", name)


if __name__ == "__main__":
    main(sys.argv[1])
