# Magnetometer-free yaw drift: offline comparison

SlimeVR boards fuse orientation on the device and usually run without a
magnetometer, so each tracker's heading drifts independently. This page
compares four server-side corrections with the current behaviour (no yaw
correction) on synthetic body motion, recorded BROAD gyro drift and the
CMU mocap corpus. Everything runs offline in virtual time from fixed seeds.
**Nothing is promoted and no runtime flag exists.** The code is test-only:
[drift.rs](../src/motion/drift.rs), [methods](../src/motion/drift/methods.rs),
[motion and drift injection](../src/motion/drift/world.rs).

## Reproduce

```powershell
.\dev.cmd test --release --offline --locked --bin SlimePanda motion::drift -- --nocapture
python -B src/motion/drift/broad_yaw.py
.\dev.cmd test --release --offline --locked --bin SlimePanda motion::drift -- --include-ignored --nocapture --test-threads=1
```

The first command needs no data and runs the synthetic set (five tests).
The Python step (3.11+, standard library, never downloads) reads the three
pinned BROAD MAT files already cached by [imu_validate.py](../tools/imu_validate.py)
and writes ignored `target/drift/broad_yaw.txt` (8,666 lines, SHA-256
`BB9382B5…3BF6AB` with Python 3.11.9). The ignored tests need that file and the 49 CMU clips in
`target/cmu-validation/`. A missing input prints a skip message; a partial
input (fewer than three BROAD trials, a truncated trace, other than 49 clips
or 66,225 frames) fails.

Speed: the synthetic test evaluates about 119,000 virtual tracker-body
seconds in 5.1 s of release-mode wall time on the development PC (about
23,000× real time). The CMU test evaluates about 27,000 virtual seconds
including BVH parsing in under 3 s.

## Error model and scoring

Five trackers: pelvis, both thighs, both shins. Measured orientation is
`Ry(drift_i(t)) · truth_i(t) · noise`, where `noise` is white rotation-vector
noise of 0.15° per axis. Truth and drift are never visible to a method; it sees
only the measured quaternions at 100 Hz (120 Hz for CMU). Each method
returns a yaw correction per tracker, and the error is `drift + correction`.

- **Synthetic drift:** per tracker, a random-sign rate of 0.04–0.10°/s
  plus a rate random walk of 0.002°/s/√s. This is the same order as the
  `drift` profile in `src/sim/profile.rs` (0.04°/s, 0.004°/s/√s), which
  states it is unmeasured on SlimeVR hardware.
- **BROAD drift:** gyro-only integration of BROAD trials 01, 21 and 39
  (myon aktos-t IMU, CC BY 4.0; [provenance](imu-validation.md)), scored
  against the optical reference. The yaw component of the world-frame
  error is unwrapped and resampled. Over 140–320 s the error reached
  +38.5° (01, at 165 s), +16.8° (21, peak at 72 s) and −39.8° (39, at 324 s), with rest-period mean gyro rates up
  to 0.008 rad/s. Those are raw, uncalibrated sensors. Trackers replay the
  three traces with alternating sign at ×0.3 (closer to an on-device-calibrated
  ICM) or ×1.
- **CMU:** the 49-clip corpus converted as in [cmu.rs](../src/cmu.rs).
  `cmu_session` joins the clips into one 648 s session (2 s slerp between
  clips, each yawed to continue the last heading) with synthetic drift at
  ×1 and three seeds. `cmu_clips_x3` runs each clip separately with ×3
  drift. I did not reuse `src/sim/`: the estimators work on per-tracker
  quaternions before the solver, the sim's IMU types are private to that
  module, and its yaw model `Ry(heading + drift)` matches this one.

Columns (degrees unless noted; means over seeds or clips, worst cases for
max, harm max and convergence):

- **abs:** RMS over trackers of absolute heading error, per tick. Without
  an external heading reference, drift common to all trackers is
  unobservable, so no method can drive this to zero.
- **rel:** per tick, RMS over the four leg trackers of their error minus the
  pelvis error. This is what the body solver sees, because the headset
  supplies common heading.
- **knee:** shin error minus thigh error, RMS over both legs.
- **converge s:** time from the first tick where the baseline rel error
  exceeds 2° until the method's rel error stays at or below
  max(half the baseline, 1°). `never` means it never settles.
- **harm RMS / harm max / false %:** the same true motion and noise with
  **zero** drift. Any nonzero error is self-inflicted. False % is the share
  of tracker-ticks with more than 1° of self-inflicted error
  (the false-correction rate).

## Methods

Parameters were chosen before any scenario was run and were not tuned to
the results.

- **none:** current behaviour.
- **hinge (a):** kinematic-chain constraint. Every 0.2 s, when the knee is
  flexed 20–140° and the shin is not vertical, the heading offset between
  the thigh and shin hinge (X) axes is a measurement of their relative drift.
  A two-state (offset, rate) Kalman filter per leg uses 5° measurement noise,
  a 0.005°/s/√s rate walk and a 12° innovation gate. The shin is corrected
  and the thigh anchors the chain.
- **zupt (b):** stationary-period bias estimation. Each tracker's orientation
  is smoothed (τ = 0.5 s) and sampled every 0.5 s. If four consecutive
  increments show tilt change ≤ 0.10° and yaw change ≤ 0.15°, the mean yaw
  rate is taken as bias (running mean, gain floor 0.05). After four such
  windows the bias is integrated as a correction through later motion.
- **gait (c):** gait-cycle heading consensus. Over a 2 s window evaluated every
  second, while the pelvis turns less than 8°, the principal horizontal
  swing direction of each leg segment (needing at least 0.10 rad
  amplitude and an aspect ratio of 6) should match the pelvis forward
  direction. The consensus is the median of the pelvis (0) and the segment
  offsets. Each tracker's deviation from the median is low-pass filtered
  and removed.
- **rate (d):** rate-domain hinge constraint adapted from the joint-axis
  and heading-drift literature for IMUs on hinge joints
  (T. Seel, J. Raisch, T. Schauer, "IMU-based joint angle measurement for
  gait analysis", *Sensors* 14(4), 6891–6909, 2014; D. Laidig, T. Schauer,
  T. Seel, "Exploiting kinematic constraints to compensate magnetic
  disturbances when calculating joint angles of approximate hinge joints
  from orientation estimates of inertial sensors", IEEE ICORR 2017). Across
  a hinge, segment angular velocities may differ only along the hinge axis.
  Over 5 s of 0.1 s quaternion increments, a grid search (±20°, 0.5° steps)
  finds the shin heading offset that minimises the component of
  `Ry(−o)·ω_shin − ω_thigh` perpendicular to the thigh hinge axis. A static
  tibial twist leaves this residual unchanged, unlike (a). The search is
  skipped below 40°/s RMS segment rate or when the minimum is not clear.
  Accepted offsets feed the same Kalman filter as (a). This is my
  adaptation: it works on fused orientations rather than raw gyro, and I
  wrote the citations from memory; they were not checked against the papers
  in this offline session.

## Scenarios

180 s at 100 Hz and five seeds (1–5) unless noted. Drift seeds are shared
across scenarios, which is why several baseline rows are identical.

| Scenario | True motion | Drift | Purpose |
|---|---|---|---|
| stand | still standing | synthetic | stationary best case |
| walk | 1 stride/s, ±25° hip swing, knee 5–35°, screw-home tibial rotation 0.15 rad per rad of flexion | synthetic | gait best case |
| walk_reconnect | walk | synthetic plus ±8° per-tracker start offsets | convergence |
| walk_turns | walk with five 90° turns over 3 s | synthetic | true turns |
| pivot | standing; three 150° pelvis pivots in 2 s, feet following 0.5/0.9 s late | synthetic | pivots |
| seated | thighs horizontal; ±15° hip rotation at 0.05 Hz and ±20° tibial rotation at 0.07 Hz | synthetic | seated leg rotation |
| slow_twist | standing; pelvis turns 0.15°/s for 120 s (18°) | synthetic | slow deliberate twist |
| biased_ref | walk with a 60° turn at 120 s | **pelvis only**, 10° gradual over 90 s | biased-reference trap |
| walk_all_drift_x3 | walk | synthetic ×3 | large drift |
| walk_torso_turned | walk; pelvis truly rotated 20° from the legs for 40–160 s | synthetic | trap for gait (mirror of biased_ref) |
| walk_toe_out | walk; left leg truly turned out 12° from 40 s | synthetic | trap for gait |
| broad_walk_x0.3 / x1 | walk | BROAD traces ×0.3 / ×1 | recorded drift |
| broad_stand_x0.3 | stand | BROAD traces ×0.3 | recorded drift at rest |
| cmu_session | 49 CMU clips joined, 648 s, 3 seeds | synthetic | recorded human motion |
| cmu_clips_x3 | each of the 49 clips separately | synthetic ×3 | recorded human motion |

## Results

### Synthetic motion and drift (5 seeds)

| Scenario | Method | abs RMS | abs p95 | abs max | rel RMS | rel p95 | rel max | knee RMS | converge s | harm RMS | harm max | false % |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| stand | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| stand | hinge | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| stand | zupt | 0.31 | 0.39 | 0.85 | 0.54 | 0.69 | 0.90 | 0.37 | 0.0 | 0.06 | 0.17 | 0.0 |
| stand | gait | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| stand | rate | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk | hinge | 7.03 | 11.50 | 18.70 | 12.98 | 21.43 | 28.38 | 2.53 | never | 1.57 | 2.62 | 39.9 |
| walk | zupt | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk | gait | 4.40 | 7.36 | 14.52 | 2.68 | 5.96 | 13.59 | 3.04 | never | 0.01 | 0.09 | 0.0 |
| walk | rate | 7.08 | 11.64 | 19.60 | 13.02 | 21.54 | 28.12 | 0.97 | never | 0.62 | 1.19 | 22.2 |
| walk_reconnect | none | 9.39 | 13.57 | 25.96 | 16.66 | 24.96 | 35.04 | 9.59 | never | 0.00 | 0.00 | 0.0 |
| walk_reconnect | hinge | 7.74 | 11.23 | 25.96 | 15.90 | 23.75 | 38.86 | 2.54 | never | 1.57 | 2.62 | 39.9 |
| walk_reconnect | zupt | 9.39 | 13.57 | 25.96 | 16.66 | 24.96 | 35.04 | 9.59 | never | 0.00 | 0.00 | 0.0 |
| walk_reconnect | gait | 4.39 | 7.76 | 19.29 | 3.68 | 7.80 | 12.06 | 3.05 | 2.0 | 0.01 | 0.09 | 0.0 |
| walk_reconnect | rate | 7.49 | 11.30 | 25.96 | 15.77 | 23.86 | 38.75 | 1.56 | never | 0.62 | 1.19 | 22.2 |
| walk_turns | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_turns | hinge | 7.03 | 11.50 | 18.70 | 12.98 | 21.43 | 28.38 | 2.53 | never | 1.57 | 2.62 | 39.9 |
| walk_turns | zupt | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_turns | gait | 4.36 | 7.25 | 14.73 | 2.74 | 6.00 | 13.43 | 3.01 | never | 0.01 | 0.09 | 0.0 |
| walk_turns | rate | 7.08 | 11.63 | 19.56 | 13.02 | 21.54 | 28.13 | 0.97 | never | 0.63 | 1.30 | 20.9 |
| pivot | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| pivot | hinge | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| pivot | zupt | 0.38 | 0.50 | 1.03 | 0.61 | 0.81 | 1.07 | 0.39 | 0.0 | 0.12 | 0.29 | 0.0 |
| pivot | gait | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| pivot | rate | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| seated | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| seated | hinge | 9.58 | 13.07 | 23.62 | 15.36 | 23.30 | 33.82 | 10.75 | never | 6.73 | 13.48 | 40.0 |
| seated | zupt | 5.78 | 9.46 | 20.16 | 6.63 | 10.79 | 14.25 | 8.51 | never | 0.02 | 0.10 | 0.0 |
| seated | gait | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| seated | rate | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| slow_twist | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| slow_twist | hinge | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| slow_twist | zupt | 4.86 | 7.85 | 18.39 | 10.82 | 17.51 | 18.49 | 0.37 | never | 4.94 | 17.98 | 16.0 |
| slow_twist | gait | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| slow_twist | rate | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| biased_ref | none | 3.40 | 4.47 | 10.00 | 7.59 | 10.00 | 10.00 | 0.00 | never | 0.00 | 0.00 | 0.0 |
| biased_ref | hinge | 3.74 | 4.74 | 10.00 | 7.81 | 10.19 | 10.21 | 2.48 | never | 1.57 | 2.62 | 39.9 |
| biased_ref | zupt | 3.40 | 4.47 | 10.00 | 7.59 | 10.00 | 10.00 | 0.00 | never | 0.00 | 0.00 | 0.0 |
| biased_ref | gait | 0.40 | 0.77 | 1.85 | 0.88 | 1.71 | 1.84 | 0.02 | 2.4 | 0.01 | 0.09 | 0.0 |
| biased_ref | rate | 3.45 | 4.52 | 10.00 | 7.62 | 10.03 | 10.03 | 0.99 | never | 0.62 | 1.19 | 24.4 |
| walk_all_drift_x3 | none | 21.09 | 34.97 | 60.48 | 38.45 | 64.02 | 82.20 | 25.54 | never | 0.00 | 0.00 | 0.0 |
| walk_all_drift_x3 | hinge | 21.03 | 34.71 | 56.11 | 38.87 | 64.39 | 84.41 | 2.57 | never | 1.57 | 2.62 | 39.9 |
| walk_all_drift_x3 | zupt | 21.09 | 34.97 | 60.48 | 38.45 | 64.02 | 82.20 | 25.54 | never | 0.00 | 0.00 | 0.0 |
| walk_all_drift_x3 | gait | 15.90 | 28.05 | 57.36 | 25.81 | 47.64 | 68.65 | 19.44 | never | 0.01 | 0.09 | 0.0 |
| walk_all_drift_x3 | rate | 21.15 | 34.90 | 56.11 | 39.27 | 65.32 | 86.22 | 2.36 | never | 0.62 | 1.19 | 22.2 |
| walk_torso_turned | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_torso_turned | hinge | 7.03 | 11.50 | 18.70 | 12.98 | 21.43 | 28.38 | 2.53 | never | 1.57 | 2.62 | 39.9 |
| walk_torso_turned | zupt | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_torso_turned | gait | 6.03 | 9.06 | 18.81 | 11.10 | 18.10 | 21.55 | 4.99 | never | 6.29 | 20.00 | 14.7 |
| walk_torso_turned | rate | 7.08 | 11.64 | 19.60 | 13.02 | 21.54 | 28.12 | 0.97 | never | 0.62 | 1.19 | 22.2 |
| walk_toe_out | none | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_toe_out | hinge | 7.03 | 11.50 | 18.70 | 12.98 | 21.43 | 28.38 | 2.53 | never | 1.57 | 2.62 | 39.9 |
| walk_toe_out | zupt | 7.03 | 11.66 | 20.16 | 12.82 | 21.34 | 27.40 | 8.51 | never | 0.00 | 0.00 | 0.0 |
| walk_toe_out | gait | 5.57 | 7.43 | 17.33 | 6.28 | 8.90 | 11.07 | 2.13 | never | 6.03 | 12.01 | 29.1 |
| walk_toe_out | rate | 7.08 | 11.64 | 19.60 | 13.02 | 21.54 | 28.12 | 0.97 | never | 0.62 | 1.19 | 21.8 |

### BROAD gyro drift on synthetic motion (5 seeds)

| Scenario | Method | abs RMS | abs p95 | abs max | rel RMS | rel p95 | rel max | knee RMS | converge s | harm RMS | harm max | false % |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| broad_walk_x0.3 | none | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |
| broad_walk_x0.3 | hinge | 5.24 | 8.35 | 14.23 | 6.08 | 9.58 | 16.95 | 2.57 | never | 1.58 | 2.67 | 39.9 |
| broad_walk_x0.3 | zupt | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |
| broad_walk_x0.3 | gait | 2.94 | 4.21 | 5.13 | 0.94 | 1.44 | 2.64 | 1.00 | 10.5 | 0.01 | 0.06 | 0.0 |
| broad_walk_x0.3 | rate | 4.98 | 8.07 | 12.99 | 5.81 | 9.34 | 16.63 | 1.33 | never | 0.62 | 1.16 | 23.3 |
| broad_walk_x1 | none | 16.31 | 26.66 | 38.54 | 25.05 | 39.13 | 57.52 | 27.94 | never | 0.00 | 0.00 | 0.0 |
| broad_walk_x1 | hinge | 16.70 | 27.23 | 43.14 | 19.30 | 31.22 | 55.75 | 3.21 | never | 1.58 | 2.67 | 39.9 |
| broad_walk_x1 | zupt | 16.31 | 26.66 | 38.54 | 25.05 | 39.13 | 57.52 | 27.94 | never | 0.00 | 0.00 | 0.0 |
| broad_walk_x1 | gait | 11.23 | 19.06 | 37.07 | 12.81 | 24.53 | 43.76 | 13.77 | never | 0.01 | 0.06 | 0.0 |
| broad_walk_x1 | rate | 19.57 | 33.16 | 63.22 | 22.69 | 39.05 | 69.66 | 9.19 | never | 0.62 | 1.16 | 23.3 |
| broad_stand_x0.3 | none | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |
| broad_stand_x0.3 | hinge | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |
| broad_stand_x0.3 | zupt | 2.59 | 3.25 | 7.36 | 4.03 | 5.03 | 7.94 | 3.31 | never | 0.10 | 0.25 | 0.0 |
| broad_stand_x0.3 | gait | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |
| broad_stand_x0.3 | rate | 4.89 | 8.00 | 11.56 | 7.51 | 11.74 | 17.26 | 8.38 | never | 0.00 | 0.00 | 0.0 |

### CMU motion with synthetic drift

| Scenario | Method | abs RMS | abs p95 | abs max | rel RMS | rel p95 | rel max | knee RMS | converge s | harm RMS | harm max | false % |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| cmu_session | none | 24.81 | 42.10 | 88.40 | 44.10 | 75.12 | 109.60 | 27.54 | never | 0.00 | 0.00 | 0.0 |
| cmu_session | hinge | 27.50 | 46.28 | 88.40 | 49.37 | 83.14 | 109.80 | 0.23 | never | 0.05 | 0.47 | 0.0 |
| cmu_session | zupt | 24.81 | 42.10 | 88.40 | 44.10 | 75.12 | 109.60 | 27.54 | never | 0.00 | 0.00 | 0.0 |
| cmu_session | gait | 21.78 | 39.49 | 90.67 | 37.22 | 70.04 | 109.18 | 25.98 | never | 5.01 | 19.94 | 75.0 |
| cmu_session | rate | 27.34 | 46.54 | 88.40 | 49.26 | 83.50 | 106.46 | 3.99 | never | 0.85 | 5.19 | 16.0 |
| cmu_clips_x3 | none | 1.40 | 2.31 | 19.96 | 1.96 | 3.23 | 16.04 | 1.69 | never | 0.00 | 0.00 | 0.0 |
| cmu_clips_x3 | hinge | 1.31 | 2.17 | 16.51 | 1.66 | 2.70 | 17.32 | 0.55 | never | 0.04 | 0.49 | 0.0 |
| cmu_clips_x3 | zupt | 1.40 | 2.31 | 19.96 | 1.96 | 3.23 | 16.04 | 1.69 | never | 0.00 | 0.00 | 0.0 |
| cmu_clips_x3 | gait | 2.39 | 3.41 | 26.11 | 3.04 | 4.46 | 19.18 | 2.72 | never | 1.56 | 19.91 | 14.0 |
| cmu_clips_x3 | rate | 1.36 | 2.23 | 17.09 | 1.83 | 3.01 | 14.40 | 1.48 | never | 0.06 | 2.31 | 0.8 |

## Findings

The promotion rule (`dominates` in [drift.rs](../src/motion/drift.rs)) says
a method may be promoted only if, in every scenario of a set, it is no worse
than the baseline by more than 0.25° rel RMS, 0.5° rel p95, 1° rel max or
1° abs max, it never self-inflicts more than 1° on the drift-free twin,
and it cuts rel RMS by at least 20% in at least half of the scenarios with
baseline rel RMS above 2°. **No method passes on the synthetic set or on
CMU.** Gait consensus passes only on the three BROAD rows, which contain
none of its traps.

- **zupt** is the safest. Whenever a tracker is still it removes nearly all
  drift (stand: rel RMS 12.82 → 0.54; pivot 12.82 → 0.61; seated 12.82 → 6.63
  from the still pelvis) with self-inflicted error ≤ 0.29°. It does nothing
  while walking, because no tracker is still, so the BROAD and CMU rows are
  unchanged. It fails the **slow deliberate twist**: 0.15°/s of true pelvis
  rotation is indistinguishable from bias, and the method cancels it (harm
  max 17.98°, 16% false). Any stillness threshold above the true rate has
  this failure, and one below the drift rate detects nothing.
- **hinge** fixes knee-relative drift (walk knee 8.51 → 2.53; CMU session
  27.54 → 0.23 with harm max 0.47°). It cannot tell drift from tibial
  rotation. With screw-home coupling it self-inflicts 2.62° (40% false) while
  walking. During **seated leg rotation** it self-inflicts 13.48° and rel RMS rises
  12.82 → 15.36. It only aligns shin to thigh, so pelvis-relative error does
  not fall.
- **rate** is immune to static twist and gives the best synthetic knee result
  (walk 8.51 → 0.97). Flexion-coupled twist still costs 1.19° (22% false),
  and on CMU it self-inflicts up to 5.19° (session) and 2.31° (clips). Its
  ±20° search cannot follow BROAD ×1 drift: knee 27.94 → 9.19, but abs max
  38.54 → 63.22 and rel max 57.52 → 69.66.
- **gait** gives the largest rel improvement on synthetic walking (walk
  12.82 → 2.68, reconnect 16.66 → 3.68 converging in 2.0 s, BROAD ×0.3
  7.51 → 0.94 in 10.5 s), and it defeats the pelvis-only biased reference
  (7.59 → 0.88). The **mirror trap** breaks it. A truly rotated torso
  (harm max 20.00°) or a truly turned-out leg (12.01°) produces the same
  measurements as a biased reference, and the method "corrects" the real pose. On
  recorded CMU motion it self-inflicts up to 19.94° (75% of tracker-ticks
  above 1° in the session) and worsens the per-clip rows (rel RMS 1.96 → 3.04).
- **True turns and pivots** are handled by every method: gait gates on pelvis
  turning, hinge and rate measure only relative yaw, and zupt sees motion.
  None of the turn and pivot rows regress against the baseline beyond the
  method's general harm.
- **converge s** is `never` almost everywhere because pelvis-relative error
  includes thigh-versus-pelvis drift, which only gait and zupt address.

## Verdict and recommendation

Nothing is promoted and no experimental flag was added. Every candidate
has a scenario where it corrects true motion, and its error there exceeds
the 1° harm limit severalfold (worst self-inflicted error 5.19° for rate, 13.48° hinge, 17.98° zupt, 20.00° gait). The information-theoretic reason is the one
[yaw-validation.md](yaw-validation.md) already found. Without an
independent heading reference, every cue here is a statement about true
relative pose (stillness, a pure hinge, swing aligned with the pelvis), and
real people violate each of those assumptions for long enough to matter.

If work continues, the most defensible next candidate combines two methods.
It would apply zupt only when **all** trackers, including the headset, are
still at once (a deliberate pose rather than a slow twist), and rate-domain
hinge correction only for the knee, capped at a few degrees and logged as a
diagnostic before it is applied. That combination is untested here. Gait
consensus should not be pursued without an independent cue that separates a
rotated torso from a drifting pelvis.

## Combination experiment (zupt_wb, knee_cap, combo): implemented, NOT yet measured

Three methods were added to the harness, using the pre-declared parameters
below (no tuning):

- **zupt_wb:** zupt where a window counts only if all five body trackers and
  the head anchor are still at once. Head stillness is a smoothed (0.5 s)
  head yaw change of at most 0.04 deg per 0.5 s hop (0.08 deg/s), so a
  0.15 deg/s deliberate twist, which moves the head too, is rejected. The
  head's yaw rate over the window is subtracted from each tracker's rate.
- **knee_cap:** the rate-domain hinge filter (d), applied to the shin only,
  multiplied by a confidence `1 / (1 + P / (2 deg)^2)` (P is the Kalman offset
  variance, 0 before the first update), slew-limited to 2 deg/s and capped at
  10 deg total.
- **combo:** zupt_wb and knee_cap corrections summed.

**Head anchor assumption.** The harness had none. Each run now carries a
simulated HMD yaw: truth is the pelvis heading (the person turns as one, so
the head follows a twist and a pivot), plus its own drift of 0.005 deg/s
(random sign, 0.0005 deg/s/sqrt(s) rate walk) and 0.02 deg white noise. It
uses separate random streams, so the tracker drift, tracker noise and the
tables above are unchanged. A real head can turn independently of the
pelvis; that case is not modelled.

**Status: no results.** The test executable was blocked by Smart App Control
on the development PC (os error 4551, "An Application Control policy has
blocked this file"), so none of the scenarios (synthetic, BROAD x0.3/x1, CMU
session, 49 clips x3) ran for the new methods. The code builds, `fmt --all
--check` and `clippy -D warnings` pass, and CI will run the tests. The
promotion rule (`dominates`) is unchanged and applies to the new names; the
assertions that "nothing dominates" cover only the original four methods plus
`none` (`NAMES[1..5]`) until the new rows are measured. **No flag was added
and nothing is promoted.** Run the reproduce commands above and read the
`dominates zupt_wb / knee_cap / combo` lines; add an opt-in flag only if one
is `true` with no tail regression.

Expected, from construction and not measured: zupt_wb behaves like zupt on
stand, pivot and seated rows and should fall silent on slow_twist; knee_cap
cannot change a drift above 10 deg and will probably keep the flexion-coupled
twist bias (about 1 deg) seen for `rate`, which would fail the 1 deg harm
limit.
## Limits

- Drift is pure yaw, additive in world frame; real fusion also leaks tilt
  error and can step on magnetic or motion disturbances.
- The synthetic drift magnitudes are assumptions. BROAD traces come from a
  different IMU without SlimeVR's on-device calibration. Traces 01 and 21
  end before 180 s and are held at their last value.
- The knee model (pure hinge plus linear screw-home) and the CMU skeleton
  (rigid, no soft tissue) understate how far real legs depart from a hinge.
- Seeds are shared and scenarios are few; the tables describe these cases,
  not population rates. Parameters were fixed once, not swept.

## Measured: whole-body stillness and capped knee correction

GitHub Actions run [Study #3](https://github.com/justinpanda-design/Slime-panda/actions/runs/51506180989), branch `study/run-1`, Windows x64 release, seed 1. Raw output: `study-results` branch, `results/study/run-1/3/`.

| Method | Helps (relative yaw RMS, deg) | Worst self-inflicted error (harm max) | CMU recorded motion |
|---|---|---|---|
| `zupt_wb` | stand 12.82 -> 0.55, pivot 12.82 -> 0.60, slow twist 12.82 -> 1.46, BROAD standing 7.51 -> 5.39 | 0.63 deg (slow twist) | no change, no harm |
| `knee_cap` | walking knee 8.51 -> 2.93 | 0.99 deg synthetic, **3.72 deg** on the CMU session | knee 27.5 -> 26.1, 6.3% false corrections |
| `combo` | both of the above | 3.72 deg on CMU | as knee_cap |

`zupt_wb` never made relative RMS or max worse in any of the 16 scenarios, including every trap. The head-anchor check fixed the slow-twist trap that defeated plain zupt (harm 17.98 -> 0.63 deg). It only helps while the whole body is still, so it does nothing during walking. `knee_cap` and `combo` fail the 1 degree harm limit on recorded CMU motion.

**Verdict:** `zupt_wb` is the first drift method with no measured harm. It is a candidate for an opt-in production option (it needs a head anchor). `knee_cap` and `combo` stay test-only.

### Production opt-in: StillBias (src/motion/stillbias.rs)

The zupt_wb rule now lives in production code and the drift harness calls it, so the measured results above are unchanged. It is **off by default** and not wired into the server. To enable, build it with `motion::stillbias::StillBias::opt_in(dt, true)` and call `step(&quaternions, head_yaw)` each tick; the result is the per-tracker yaw correction `Ry(c) * measured`. With `opt_in(dt, false)` `step` returns zeros.


## Measured: production stillbias

GitHub Actions [Study #8](https://github.com/justinpanda-design/Slime-panda/actions/runs/51524729751), seed 1, realistic posture. Raw output: `study-results` branch, `results/study/run-1/8/`.

The drift harness now calls the production `motion::stillbias` code. All 32 `zupt_wb` and `combo` rows are byte-identical to Study #3, and the 9 drift tests pass. Enable it with `StillBias::opt_in(dt, true)` (off by default; needs a head anchor).
