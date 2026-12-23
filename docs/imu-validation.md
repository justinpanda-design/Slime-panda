# Measured gyro versus optical orientation

How much does a measured angular rate help over 21 ms, and how much error
accumulates if we integrate without corrections? These standalone checks use
three public BROAD trials. The reference comes from a separate optical system.

## Reproduce

From the repository root, use Python 3.11 or later (standard library only).
`python` below means the path to your interpreter.

```powershell
python -B tools/imu_test.py
python -B tools/imu_validate.py --fetch
python -B tools/imu_validate.py
```

Only `--fetch` permits network access. It downloads missing MAT files from
the authors' repository into ignored `target/imu/broad/` (about 15 MB total)
and runs the checks. Every run verifies each file's pinned SHA-256 before
parsing. A mismatch stops the run; remove the affected cache file before
retrying `--fetch`. The last command works offline. The five unit tests
use synthetic fixtures and need no downloads. No uploads, tracker access,
application build or package installation are required.

## Source and license

[BROAD, revision 7e2f8189, data_mat](https://github.com/dlaidig/broad/tree/7e2f8189bb4a3ac91eae32c69b6bc87f08a6e2ad/data_mat)
is released under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
per the [authors' license statement](https://github.com/dlaidig/broad/blob/7e2f8189bb4a3ac91eae32c69b6bc87f08a6e2ad/README.md#license).
Credit: D. Laidig, M. Caruso, A. Cereatti and T. Seel,
[BROAD—A Benchmark for Robust Inertial Orientation Estimation](https://doi.org/10.3390/data6070072),
*Data* 6(7), 72 (2021). The embedded metadata credits Kai Brands for
recording and Daniel Laidig for conversion. It identifies a myon aktos-t
IMU and eight OptiTrack Flex13 cameras. The script reads unchanged data,
derives the metrics below and uses no upstream example or estimator code.
Filenames and hashes are in [imu_validate.py](../tools/imu_validate.py).

## Method

Use the supplied synchronized, aligned sensor-to-ENU optical quaternions
(`opt_quat`, scalar first), body angular rates (`imu_gyr`, rad/s) and
`sampling_rate` of 2000/7 Hz. For a time step `dt`, right-multiply the
orientation by the rotation vector `rate * dt` converted to a quaternion.
Normalize orientations. Score shortest rotation distance in degrees:
`2 acos(min(1, abs(dot(estimate, reference))))`, converted from radians.

- **Hold and gyro forecast:** For every overlapping six-interval window
  (21 ms) entirely inside `movement` with valid optical endpoints, start
  both methods at the optical orientation. Hold that pose or advance it
  using only the gyro at the start. Compare both to the optical endpoint.
  Missing interior optical samples do not affect this comparison.
- **Integrated:** Initialize once at the first valid moving optical pose.
  Integrate every subsequent interval using its starting gyro, including
  through optical gaps and pauses. Score only later moving samples with
  valid optical references. No resets, bias fitting, acceleration or
  magnetometer corrections.

## Results

Measured with Python 3.11.9. Values are **RMS / nearest-rank p95** in
degrees per trial. Fresh download and offline replay gave identical output.

| Trial | Moving samples | Forecast pairs | Hold | Gyro forecast | Integrated samples | Integrated |
|---|---:|---:|---:|---:|---:|---:|
| 01 slow rotation A | 36,007 | 35,776 | 1.9839 / 3.2917 | 0.4634 / 0.9408 | 35,854 | 18.9166 / 29.7071 |
| 21 fast combined | 33,695 | 33,440 | 8.4779 / 12.1529 | 1.0399 / 1.8694 | 33,487 | 17.1865 / 26.4228 |
| 39 disturbed mixed | 56,309 | 56,205 | 4.8374 / 8.6445 | 1.5768 / 3.6842 | 56,270 | 41.7078 / 66.1019 |

The gyro reduced both short-horizon metrics on all three trials. The
forecast assumes an accurate starting pose and immediate angular-rate
access. The integrated column shows the cost of relying on gyro alone
over a much longer period; it measures errors throughout movement, not
the final offset. The optical reference has measurement and alignment
uncertainty. Overlapping windows are correlated, and these three selected
conditions cover only part of the 39-trial benchmark.

The Python results describe sensor-level baselines. The Rust engine receives
tracker orientations and estimates motion from successive poses. This
experiment does not run its predictor, evaluate firmware fusion, reproduce
packet latency, or establish joint, yaw-only or worn-tracker accuracy.

## Rust Motion replay on decimated optical poses

After caching the MAT files above, run from the repository root:

```powershell
python -B tools/imu_validate.py --fixtures
.\dev.cmd test --release --offline --locked --bin SlimePanda motion::broad::optical_replay -- --ignored --exact --nocapture
```

With a configured Rust toolchain, `cargo` can replace `.\dev.cmd`. All
locked build dependencies must already be cached. The test is ignored
by default and never downloads data. When all fixtures are absent it prints
a skip message and returns successfully even with `--include-ignored`;
partial or malformed sets fail. `--fixtures` rewrites `01.bin`, `21.bin`
and `39.bin` under ignored `target/imu/broad/` from hash-checked inputs.
Each contains `BROADv1\n` followed by at most 200,000 rows at 3.5 ms:
a movement byte and four normalized little-endian f64 components (wxyz;
all zero for missing reference). The three files total about 7 MB.

### Causal protocol

The [test](../src/motion/broad.rs) calls production `Motion::update` and
`Motion::predict`. **Synthetic tracker packets are decimated optical
orientations**, with no gyro, fusion, interpolation or added noise. The
optical recording is independent of the Rust engine, but input and target
here share the same instrument. This isolates prediction on recorded motion;
it cannot measure IMU accuracy or the benefit of filtering tracker noise.

- Start a fresh `Motion` per trial and horizon, with identity neutral.
  Deliver every third row starting at index zero (10.5 ms spacing).
  Skip missing packets and mark the first update after a miss unreliable.
  Issue forecasts only from two consecutive valid packets. Use all
  available history, including rest; only the score uses the movement flag.
- Freeze each forecast before processing later samples. For target time
  `t + H` after the latest packet at `t`, call `predict(t + H - 4 ms, 1.0)`
  because Motion adds 4 ms. Horizons 10.5, 21 and 42 ms model zero, one
  and three missed intervening updates. Motion retains its 20 ms time
  and 8° advance caps. Intermediate updates can inform later forecast
  starts only. These are isolated gaps, without a loss-recovery schedule.
- Hold repeats the latest packet. Raw extrapolation takes the shortest
  world-frame rotation between the last two packets and applies it to
  the latest pose scaled by `H / 10.5 ms`, without smoothing or caps.
  Score all three against the same valid moving optical target before
  delivering it. The original BROAD alignment and sampling are retained.

### Focused release results

Errors are **RMS / p95 / peak** in degrees. Regressions count paired
targets where Motion error exceeded hold / raw error by **more than 1°**.
The test checks exact paired counts, finite errors and lower Motion RMS
than hold in each row. Raw comparisons and tails are diagnostic.

| Trial | H (ms) | Pairs | Hold | Raw | Motion | Regressions |
|---|---:|---:|---:|---:|---:|---:|
| 01 | 10.5 | 11926 | 0.995/1.654/3.255 | 0.170/0.341/1.062 | 0.374/0.666/2.105 | 0/12 |
| 01 | 21 | 11914 | 1.984/3.296/6.465 | 0.473/0.958/2.842 | 0.693/1.343/4.364 | 5/102 |
| 01 | 42 | 11903 | 3.924/6.448/12.056 | 1.342/2.701/8.139 | 2.484/4.217/9.383 | 4/7215 |
| 21 | 10.5 | 11151 | 4.244/6.091/8.453 | 0.416/0.730/5.644 | 0.657/1.179/3.943 | 0/32 |
| 21 | 21 | 11144 | 8.477/12.153/16.823 | 1.134/2.041/9.560 | 2.299/4.423/9.046 | 1/3452 |
| 21 | 42 | 11130 | 16.893/24.134/32.762 | 3.371/6.057/15.696 | 10.330/16.323/25.012 | 3/10347 |
| 39 | 10.5 | 18752 | 2.435/4.349/17.576 | 0.583/1.336/5.547 | 1.160/2.576/11.081 | 240/1805 |
| 39 | 21 | 18750 | 4.835/8.648/34.733 | 1.672/3.870/16.047 | 2.804/6.084/27.023 | 791/2942 |
| 39 | 42 | 18746 | 9.430/16.941/67.017 | 5.072/11.929/46.605 | 7.181/13.150/59.349 | 1249/8797 |

Motion improved on hold RMS throughout. Raw achieved lower RMS and p95
in every row. At 42 ms on trial 21, Motion exceeded raw by more than
1° on 10,347 of 11,130 forecasts. That horizon exceeds Motion's time cap.
Motion had smaller peaks than raw on trial 21 at 10.5 and 21 ms only.
Trial 39 also exposed regressions against hold, including 791 of 18,750
forecasts at 21 ms. Its disturbance label describes the original trial;
this replay does not inject magnetic disturbances into the optical poses.

### Noise sensitivity at 21 ms

The same Rust test also adds independent, uniformly distributed rotation
vector components in ±0.4° or ±1.5° to each delivered pose, left-multiplied
in world space. The bounds are per axis. The generator restarts from seed
42 for each trial and amplitude. Targets stay unmodified. A zero-amplitude
control reproduces the original 21 ms results.

An experimental blend favors raw extrapolation when the last two rotation
steps agree. For their mean squared vector length `s` (squared length of
the mean), squared difference `d`, and angles expressed in radians, the
raw weight is `s / (s + d + radians(0.1)²)`. Interpolate along the short
quaternion arc from Motion toward raw. Without both steps use Motion.

| Trial | Noise ±° | Raw RMS | Motion RMS | Blend RMS / p95 / peak (°) | Blend worse by >1° vs Motion |
|---|---:|---:|---:|---:|---:|
| 01 | 0 | 0.473 | 0.693 | 0.491 / 0.989 / 3.529 | 0 |
| 01 | 0.4 | 1.523 | 1.153 | 1.203 / 1.896 / 3.962 | 47 |
| 01 | 1.5 | 5.446 | 2.355 | 2.678 / 4.152 / 7.141 | 1,179 |
| 21 | 0 | 1.134 | 2.299 | 1.145 / 2.063 / 7.751 | 18 |
| 21 | 0.4 | 1.841 | 2.440 | 1.790 / 2.922 / 7.996 | 299 |
| 21 | 1.5 | 5.545 | 3.810 | 4.349 / 6.582 / 9.815 | 3,555 |
| 39 | 0 | 1.672 | 2.804 | 1.878 / 4.454 / 14.993 | 295 |
| 39 | 0.4 | 2.204 | 2.895 | 2.183 / 4.679 / 14.968 | 549 |
| 39 | 1.5 | 5.651 | 3.650 | 3.622 / 6.418 / 18.123 | 2,896 |

At ±1.5° Motion beat raw on RMS in all three trials. The blend improved
RMS over Motion in six of nine rows but regressed in three, including
3,555 individual regressions over one degree on noisy trial 21. It
remains test-only. The injected noise is a sensitivity check; its
distribution has not been measured on SlimeVR hardware.
