"""
Raw IMU logger for the accelerometer prototype (Pico 2 W + MPU-6050, MicroPython).

Records raw accelerometer (m/s^2) and gyroscope (deg/s) readings at 100 Hz to a
CSV file on the Pico, using exactly the same sensor settings as the main firmware
(+/-4 g, +/-2000 deg/s, ~44 Hz on-chip low-pass, I2C1 on GP26/GP27).

Use:
  1. In Thonny, stop the main script (Stop button) so it is not using the sensor.
  2. Edit TEST_NAME and DURATION_S below, then run this file.
  3. The LEDs on lines 1-12 are not used. The Pico's own LED is on while recording.
  4. When it finishes, download the CSV with Thonny (View > Files, right-click > Download).

Columns: t_ms, ax, ay, az (m/s^2), gx, gy, gz (deg/s)
"""
from machine import Pin, I2C
import time

TEST_NAME = "static_01"     # file name: <TEST_NAME>.csv
DURATION_S = 60             # recording length
START_DELAY_S = 3           # time to take your hands off the car
SAMPLE_HZ = 100

I2C_ID, SDA, SCL, FREQ = 1, 26, 27, 400_000
ADDR = 0x68
G = 9.80665


def w(i2c, reg, val):
    i2c.writeto_mem(ADDR, reg, bytes([val]))


def s16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def main():
    i2c = I2C(I2C_ID, sda=Pin(SDA), scl=Pin(SCL), freq=FREQ)
    if ADDR not in i2c.scan():
        raise OSError("MPU-6050 not found - check wiring")
    w(i2c, 0x6B, 0x80); time.sleep_ms(100)   # reset
    w(i2c, 0x6B, 0x01); time.sleep_ms(10)    # wake, gyro clock
    w(i2c, 0x1A, 0x03)                       # ~44 Hz low-pass (same as firmware)
    w(i2c, 0x19, 9)                          # 100 Hz
    w(i2c, 0x1B, 0x18)                       # +/-2000 deg/s
    w(i2c, 0x1C, 0x08)                       # +/-4 g
    ascale, gscale = G / 8192.0, 1.0 / 16.4

    try:
        led = Pin("LED", Pin.OUT)
    except (TypeError, ValueError):
        led = None

    print("Starting in %d s - hands off" % START_DELAY_S)
    time.sleep(START_DELAY_S)
    fname = TEST_NAME + ".csv"
    n_total = DURATION_S * SAMPLE_HZ
    period = 1000 // SAMPLE_HZ
    late = 0
    with open(fname, "w") as f:
        f.write("t_ms,ax,ay,az,gx,gy,gz\n")
        if led:
            led.on()
        t0 = time.ticks_ms()
        nxt = t0
        buf = []
        for n in range(n_total):
            d = i2c.readfrom_mem(ADDR, 0x3B, 14)
            t = time.ticks_diff(time.ticks_ms(), t0)
            buf.append("%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\n" % (
                t,
                s16(d[0], d[1]) * ascale, s16(d[2], d[3]) * ascale, s16(d[4], d[5]) * ascale,
                s16(d[8], d[9]) * gscale, s16(d[10], d[11]) * gscale, s16(d[12], d[13]) * gscale))
            if len(buf) >= 50:               # write in blocks to keep timing steady
                f.write("".join(buf))
                buf = []
            nxt = time.ticks_add(nxt, period)
            wait = time.ticks_diff(nxt, time.ticks_ms())
            if wait > 0:
                time.sleep_ms(wait)
            else:
                late += 1
                nxt = time.ticks_ms()
        if buf:
            f.write("".join(buf))
    if led:
        led.off()
    print("Saved %s: %d samples, %d late" % (fname, n_total, late))


main()
