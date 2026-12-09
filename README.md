# RC Car Accelerometer: Filter Simulation and Data Logging

Simulation and logging tools for the accelerometer LED-bar prototype built for MANU 330 (UBC), Group B4, Sub-Project 2. The prototype uses a Raspberry Pi Pico 2 W and an MPU6050 IMU. It shows the car's acceleration on a 12-line LED bar.

## Why this exists

An accelerometer can't tell tilt from acceleration, and a gyroscope drifts. The prototype's firmware combines the two with a median filter, an extended Kalman filter (EKF) and a low-pass filter. Bench testing showed the display working, but it couldn't show how accurate the filter is, or how it fails, without a known reference motion.

This repository runs the firmware's own filter code on a computer, feeds it synthetic sensor data with a known true answer, and measures the error. It also includes tools to log raw data from the real prototype and replay it through the same filter, so simulated and measured behaviour can be compared directly. The results appear in Section E.4 and Appendix B.5 of the group's report.

## Files

| File | Runs on | What it does |
|---|---|---|
| `firmware_filter.py` | Computer | The signal-processing classes copied from the firmware (Appendix X of the report): median filters, stillness detector, gravity/gyro-bias EKF and low-pass filter. Hardware calls (I²C, LED pins) are left out; the logic and constants are unchanged. |
| `run_sim.py` | Computer | Generates synthetic IMU data for six test cases, runs it through the filter, prints summary results and saves full time histories to `traces.json`. |
| `drive_metrics.py` | Computer | Computes steady-state error and false-LED statistics for the 90 s drive-cycle case. |
| `make_figures.py` | Computer | Draws the three report figures from `traces.json`. |
| `imu_logger.py` | Pico (MicroPython) | Logs raw accelerometer and gyroscope data at 100 Hz to a CSV on the Pico, using the same sensor settings as the firmware. |
| `replay_log.py` | Computer | Computes the mean and standard deviation of a logged CSV, then replays it through the filter and writes the filter output to `<name>_filtered.csv`. |

## Requirements

- Python 3.8 or newer. The simulation and replay scripts use only the standard library.
- `matplotlib`, for `make_figures.py` only: `pip install matplotlib`
- For `imu_logger.py`: a Pico 2 W running MicroPython, with Thonny or any other way to run a script and copy files off the board.

## Usage

### Simulation

Run from inside the repository folder:

```
python run_sim.py         # prints results, writes traces.json (~2.4 MB, about 10 s)
python drive_metrics.py   # steady-state drive-cycle metrics
python make_figures.py    # writes Figure_28/29/30 PNGs
```

Use `python3` on macOS and Linux. All random noise uses fixed seeds, so every run gives the same numbers.

### Logging and replaying real data

1. Stop the main firmware in Thonny so it releases the sensor.
2. In `imu_logger.py`, set `TEST_NAME` and `DURATION_S`, then run it on the Pico. Keep the car still and level for the first 2 s.
3. Copy the CSV off the Pico (Thonny: View → Files, right-click → Download).
4. On the computer: `python replay_log.py static_01.csv`

`replay_log.py` calibrates from the first 2 s of each file, the same way the firmware does at start-up.

## How the simulation works

**Sensor model.** The body frame has x forward and z up, sampled at 100 Hz. For pitch angle θ and forward acceleration a:

- Accelerometer: fₓ = a·cos θ − g·sin θ, f_z = a·sin θ + g·cos θ, plus Gaussian noise
- Gyroscope: dθ/dt plus a constant bias and Gaussian noise, clipped at ±2000 °/s

Two noise levels are used:

| Level | Accelerometer σ | Gyroscope σ | Basis |
|---|---|---|---|
| Bench | 0.03 m/s² | 0.05 °/s | MPU6050 datasheet noise over a ~44 Hz bandwidth |
| Driving | 0.30 m/s² | 2.0 °/s | Assumed motor and road vibration; to be replaced with logged data |

**Test cases.** Every case starts from a level, still calibration.

| # | Case | Noise |
|---|---|---|
| 1 | 20° nose-up tilt at 20 °/s, held 2 s, returned; no motion | Bench |
| 2 | 90° flip at 450 °/s, held 3 s | Bench |
| 3 | +3 m/s² for 2 s | Driving |
| 4 | −3 m/s² (braking) for 2 s | Driving |
| 5 | +3 m/s² sustained for 6 s (past the firmware's 3 s plausibility limit) | Driving |
| 6 | 90 s drive cycle: random 1–4 m/s² acceleration and braking steps, ±8° slopes, gyro bias of (0.5, −0.4, 0.3) °/s unknown to the calibration; 10 runs with different seeds | Driving |

**Metrics.**

- Maximum false reading when the true acceleration is zero
- Reading at fixed times during a step
- 90% rise time
- RMS error overall, and in steady state (at least 0.6 s from a step change)
- Learned gyroscope bias compared with the true bias
- Share of zero-acceleration time when an LED would falsely light (reading outside the 0.25 m/s² deadband)

## Results

| Case | Result |
|---|---|
| 20° tilt | Maximum false reading 0.08 m/s² (3.35 m/s² without tilt correction); no LED lit |
| 90° flip | Peak false reading 0.99 m/s², above the deadband for 0.54 s in total; tilt estimate settles at 90.0° |
| 3 m/s² for 2 s | Reads 2.75 / 2.72 / 2.57 m/s² at 0.5 / 1 / 2 s; 90% rise in 0.35 s |
| Braking −3 m/s² | Reads −2.80 / −2.59 m/s² at 1 / 2 s |
| 6 s sustained | Plausibility recovery triggers at 3.05 s; reading falls to ~0 by 4 s (a known limitation) |
| 90 s drive cycle | RMS error 0.55 m/s² overall (mostly lag at step changes); 0.11 m/s² in steady state (95th percentile 0.21); pitch bias learned as −0.35 to −0.49 °/s (true −0.40); false LEDs 1.2% of level, zero-acceleration time |

## How it was developed

The simulation was built alongside the firmware and used to check each filter change before it went onto the hardware:

1. **Tilt compensation.** The first firmware subtracted a fixed gravity offset, so tilting the car 20° read as about 3.4 m/s² of acceleration. A gravity tracker driven by the gyroscope was added, and the simulated 20° tilt dropped below 0.1 m/s².
2. **Gyroscope range.** On the bench, holding the car at 90° left about 8 m/s² of false acceleration. The simulation reproduced this: the gyroscope's ±250 °/s range saturated during a quick hand flip, so the tilt estimate stopped short. The range was raised to ±2000 °/s, and a plausibility check was added that re-aligns the tilt estimate after 3 s of sustained "acceleration" or when the gyroscope saturates.
3. **Extended Kalman filter.** The simple gravity tracker was replaced by an EKF that estimates both the gravity direction and the gyroscope bias. In the first EKF version, learning the bias during hard acceleration drove it to about −8 °/s. Bias learning was then limited to still or gentle-motion periods (below 0.3 m/s²).
4. **Current version.** For the report, the filter classes were transcribed from the final firmware (Appendix X) into `firmware_filter.py`, and the test cases were re-run with fixed seeds so the published numbers can be reproduced.

## Limitations

- **Algorithm only.** The results verify the algorithm, not the prototype. The inputs are idealised steps, the vibration is white noise rather than real motor and road vibration, and the motion is pitch only.
- **No timing model.** Timing on the microcontroller is not modelled. MicroPython speed on the Pico, and C on a production MCU without an FPU, still need to be measured.
- **Sustained acceleration fades.** About 14% of a sustained acceleration is absorbed into the tilt estimate by 2 s, and the reading is deliberately dropped after 3 s.
- **Production sensor not modelled.** Noise levels assume the MPU6050. The production IMU will differ.

## Next steps

- Log stationary, tilt and driving data on the prototype with `imu_logger.py`.
- Replace the assumed driving noise in `run_sim.py` (`DRIVE = dict(acc_sd=..., gyr_sd=...)`) with measured values and re-run.
- Compare replayed logs with an independent reference, such as a phone accelerometer mounted beside the board.

## Acknowledgements

Developed by Owen Reid for MANU 330 Group B4, with AI assistance (Claude) for code debugging/troubleshooting
