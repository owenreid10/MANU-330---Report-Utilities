"""Filter chain transcribed from the report's Appendix X (current version, Dec 2 2026).
Only the signal-processing classes are copied; hardware (I2C, Pin, LEDs) is left out.
Logic and constants are unchanged from the appendix."""
import math

SAMPLE_HZ = 100
MEDIAN_WINDOW = 5
SMOOTH_TAU_S = 0.10
DEADBAND_MS2 = 0.25
HYSTERESIS_MS2 = 0.20

GYRO_SIGN = 1
GYRO_MEDIAN = 3
GYRO_NOISE_DPS = 0.1
GYRO_BIAS_DRIFT_DPS = 0.01
GYRO_BIAS_CAL_DPS = 0.1
GYRO_BIAS_LIMIT_DPS = 10.0
BIAS_LEARN_MAX_MS2 = 0.3
ACC_NOISE_STILL_MS2 = 0.05
ACC_NOISE_MS2 = 0.5
ACC_NOISE_ACCEL_MS2 = 2.5
ACC_NOISE_RECOVER_MS2 = 0.1
GRAVITY_ACTIVE_MS2 = 0.5
MAX_SUSTAINED_ACCEL_S = 3.0
GYRO_SAT_DPS = 1950

STILL_GYRO_DPS = 3.0
STILL_ACC_STD = 0.20
STILL_WINDOW_S = 0.25
STILL_TIME_MS = 500

G = 9.80665
DEG2RAD = math.pi / 180.0


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def _skew(v):
    return [[0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0]]


def _norm(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _matmul(A, B):
    n = len(B)
    m = len(B[0])
    out = []
    for Ai in A:
        row = [0.0] * m
        for k in range(n):
            a = Ai[k]
            if a != 0.0:
                Bk = B[k]
                for j in range(m):
                    row[j] += a * Bk[j]
        out.append(row)
    return out


def _transpose(A):
    return [list(r) for r in zip(*A)]


def _inv3(m):
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    A = e * i - f * h
    B = -(d * i - f * g)
    C = d * h - e * g
    det = a * A + b * B + c * C
    if abs(det) < 1e-12:
        return None
    D = -(b * i - c * h)
    E = a * i - c * g
    F = -(a * h - b * g)
    Gc = b * f - c * e
    H = -(a * f - c * d)
    I = a * e - b * d
    k = 1.0 / det
    return [[A * k, D * k, Gc * k],
            [B * k, E * k, H * k],
            [C * k, F * k, I * k]]


class Median:
    def __init__(self, n):
        self.n = n
        self.buf = []

    def update(self, x):
        self.buf.append(x)
        if len(self.buf) > self.n:
            self.buf.pop(0)
        return sorted(self.buf)[len(self.buf) // 2]


class LowPass:
    def __init__(self, tau, start=0.0):
        self.tau = tau
        self.y = start

    def update(self, x, dt):
        self.y += dt / (self.tau + dt) * (x - self.y)
        return self.y


class StillDetector:
    def __init__(self, accel_start):
        self.mean = list(accel_start)
        self.var = [0.0, 0.0, 0.0]
        self.quiet_ms = 0.0
        self.is_still = False

    def update(self, acc, gyr, gyro_bias_dps, dt):
        k = dt / (STILL_WINDOW_S + dt)
        worst_var = 0.0
        for i in range(3):
            d = acc[i] - self.mean[i]
            self.mean[i] += k * d
            self.var[i] += k * (d * d - self.var[i])
            if self.var[i] > worst_var:
                worst_var = self.var[i]
        acc_std = math.sqrt(worst_var)
        rot = max(abs(gyr[i] - gyro_bias_dps[i]) for i in range(3))
        if acc_std < STILL_ACC_STD and rot < STILL_GYRO_DPS:
            self.quiet_ms += dt * 1000
        else:
            self.quiet_ms = 0.0
        self.is_still = self.quiet_ms >= STILL_TIME_MS
        return self.is_still


class GravityEKF:
    def __init__(self, g0, gyro_bias_dps):
        self.g = list(g0)
        self.g0 = list(g0)
        self.b = [x * DEG2RAD for x in gyro_bias_dps]
        P = [[0.0] * 6 for _ in range(6)]
        for i in range(3):
            P[i][i] = 0.1 ** 2
            P[i + 3][i + 3] = (GYRO_BIAS_CAL_DPS * DEG2RAD) ** 2
        self.P = P
        self.accel_time = 0.0
        self.recovering = False

    def bias_dps(self):
        return [x / DEG2RAD for x in self.b]

    def update(self, acc, gyr_dps, dt, still, lin_mag, saturated):
        if lin_mag > GRAVITY_ACTIVE_MS2:
            self.accel_time += dt
        else:
            self.accel_time = 0.0
            self.recovering = False
        if saturated or self.accel_time > MAX_SUSTAINED_ACCEL_S:
            self.recovering = True

        s = GYRO_SIGN
        g = self.g
        w = [s * (gyr_dps[i] * DEG2RAD - self.b[i]) for i in range(3)]
        # Predict
        wxg = _cross(w, g)
        before = _norm(g)
        gp = [g[i] - dt * wxg[i] for i in range(3)]
        after = _norm(gp)
        if after > 0:
            k = before / after
            gp = [v * k for v in gp]
        Sw = _skew(w)
        Sg = _skew(g)
        F = [[1.0 if i == j else 0.0 for j in range(6)] for i in range(6)]
        for i in range(3):
            for j in range(3):
                F[i][j] -= dt * Sw[i][j]
                F[i][j + 3] = -dt * s * Sg[i][j]
        P = _matmul(_matmul(F, self.P), _transpose(F))
        qg = (G * GYRO_NOISE_DPS * DEG2RAD) ** 2 * dt
        qb = (GYRO_BIAS_DRIFT_DPS * DEG2RAD) ** 2 * dt
        for i in range(3):
            P[i][i] += qg
            P[i + 3][i + 3] += qb
        # Update
        if still:
            sig = ACC_NOISE_STILL_MS2
        elif self.recovering:
            sig = ACC_NOISE_RECOVER_MS2
        elif lin_mag < GRAVITY_ACTIVE_MS2:
            sig = ACC_NOISE_MS2
        else:
            sig = ACC_NOISE_ACCEL_MS2
        r = sig * sig
        S = [[P[i][j] + (r if i == j else 0.0) for j in range(3)] for i in range(3)]
        Si = _inv3(S)
        if Si is not None:
            K = _matmul([row[:3] for row in P], Si)
            learn = still or (lin_mag < BIAS_LEARN_MAX_MS2 and not self.recovering)
            if not learn:
                for i in range(3, 6):
                    K[i] = [0.0, 0.0, 0.0]
            y = [acc[i] - gp[i] for i in range(3)]
            dx = [K[i][0] * y[0] + K[i][1] * y[1] + K[i][2] * y[2] for i in range(6)]
            gp = [gp[i] + dx[i] for i in range(3)]
            lim = GYRO_BIAS_LIMIT_DPS * DEG2RAD
            self.b = [max(-lim, min(lim, self.b[i] + dx[i + 3])) for i in range(3)]
            KP = _matmul(K, P[:3])
            P = [[P[i][j] - KP[i][j] for j in range(6)] for i in range(6)]
            for i in range(6):
                for j in range(i + 1, 6):
                    v = 0.5 * (P[i][j] + P[j][i])
                    P[i][j] = v
                    P[j][i] = v
        self.g = gp
        self.P = P

    def tilt_deg(self):
        dot = sum(a * b for a, b in zip(self.g, self.g0))
        n = _norm(self.g) * _norm(self.g0)
        if n == 0:
            return 0.0
        return math.acos(max(-1.0, min(1.0, dot / n))) / DEG2RAD


class Processor:
    def __init__(self, cal):
        accel_mean, gyro_mean = cal
        self.acc_med = [Median(MEDIAN_WINDOW) for _ in range(3)]
        self.gyr_med = [Median(GYRO_MEDIAN) for _ in range(3)]
        self.smooth = [LowPass(SMOOTH_TAU_S) for _ in range(3)]
        self.still_det = StillDetector(accel_mean)
        self.ekf = GravityEKF(accel_mean, gyro_mean)
        self.lin_mag = 0.0

    def step(self, acc, gyr, dt):
        saturated = max(abs(gyr[0]), abs(gyr[1]), abs(gyr[2])) > GYRO_SAT_DPS
        a = [self.acc_med[k].update(acc[k]) for k in range(3)]
        w = [self.gyr_med[k].update(gyr[k]) for k in range(3)]
        still = self.still_det.update(acc, w, self.ekf.bias_dps(), dt)
        self.ekf.update(a, w, dt, still, self.lin_mag, saturated)
        lin = [self.smooth[k].update(a[k] - self.ekf.g[k], dt) for k in range(3)]
        self.lin_mag = _norm(lin)
        if still:
            lin = [0.0, 0.0, 0.0]
        return lin, still
