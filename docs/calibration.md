# Calibration beyond the neutral pose

Default calibration is unchanged: a still neutral hold of 0.5 s, `out = q * neutral^-1`
(`src/motion.rs`). This page records what `mocap-sim` says about improving it, and
the one experimental method that is available. Everything is simulation: the error
terms are the assumptions in `docs/simulation.md`, not measurements.

## What each error does

Sim IMU: `q = Ry(heading) * seg * wobble * mount`. In the hold, `seg = n`, the wearer's
real pose (1 to 2 degrees off the assumed neutral in `noisy` and `drift`).

- **Mount rotation `M`** cancels exactly in `q * neutral^-1`.
- **Heading `H`** (per board yaw, `drift` and `combined`) survives as `H * seg * n^-1 * H^-1`. It is
  observable: during a leg swing about the body's lateral axis, the rotation axis in
  solver axes is `H * x`.
- **Pose error `n`** survives as `seg * n^-1`. It cancels out of every rotation measured
  from the hold, so no motion measured from the hold can see it. Separating `n` from
  `M` needs a body-fixed reference (a wall, a table edge, a second known pose), which
  the sim does not model. Guided leg swings and knee-hinge constraints do not
  provide one: they fix the axis, not the roll about it. The tilt of a straight leg
  about its own hip axis stays unobservable.
- **Longer stillness** only averages white noise and quantization (0.02 degree after
  50 samples). It cannot change `n`, so it is not run as a method. The `oracle` rows
  below bound it.

## Options (`mocap-sim --calibration`)

| Value | Meaning |
|---|---|
| `neutral` | Default. Byte-identical to the previous output (checked by file hash). |
| `control` | Adds the guided swing to the timeline, corrects nothing. Required baseline for the two below (see Timeline). |
| `swing` | After the hold, a guided leg swing. Each leg sensor's dominant swing axis is aligned to the lateral axis (heading and tilt). |
| `swing-yaw` | The same, correcting only the heading part. |
| `oracle` | Zero pose error and zero heading offset. A bound, not a method. |

`swing` and `swing-yaw` are also `Config::calibration` (hidden `--calibration` on the solver
commands; default `neutral`). The solver reports status `swing` until the swing has
been seen (at least 1 s of rotation above 8 degrees) and has stopped for 0.5 s, or 15 s pass.
Only the four leg sensors are corrected. A swing that is not a clean hinge (dominant
axis under 90% of rotation energy) leaves that sensor uncorrected. Code:
`src/calibration.rs`, `src/skeleton.rs`.

### Timeline

The sim inserts four 1 s cycles of +-30 degrees (rigid straight legs) and a 1 s pause
between the hold and the approach, so scoring starts 5 s later. Because every packet
draws randomness in time order, a longer timeline gives different loss patterns and
fusion states. The `control` row has the same timeline and no correction. **Compare
swing methods with `control`, not `neutral`.** `neutral` against `control` differs by
up to 3 mm ankle RMS in `lossy` and 19 mm in `combined` development, which is realization
noise and pre-roll, not method.

## Results (seed 1, 49 clips, same pooling as `simulation.md`)

Ankle RMS / p95 / max (mm), knee RMS (mm), knee angle RMS (deg).

| Profile | Split | Method | Ankle RMS / p95 / max | Knee RMS | Knee angle RMS |
|---|---|---|---|---|---|
| noisy | dev | neutral | 45.4 / 68.6 / 1,018 | 25.5 | 3.44 |
| noisy | dev | control | 45.5 / 68.5 / 1,016 | 25.4 | 3.43 |
| noisy | dev | swing-yaw | 45.5 / 68.3 / 1,015 | 25.3 | 3.43 |
| noisy | dev | oracle | 32.6 / 40.8 / 1,013 | 14.4 | 1.92 |
| noisy | held-out | neutral | 51.7 / 94.0 / 581 | 32.0 | 3.40 |
| noisy | held-out | control | 51.9 / 95.0 / 606 | 31.9 | 3.36 |
| noisy | held-out | swing-yaw | 51.8 / 95.4 / 609 | 31.9 | 3.36 |
| noisy | held-out | oracle | 22.3 / 39.4 / 576 | 13.6 | 1.90 |
| drift | dev | neutral | 37.1 / 61.6 / 1,010 | 18.4 | 2.01 |
| drift | dev | control | 37.1 / 61.4 / 1,011 | 18.6 | 1.99 |
| drift | dev | swing | 33.1 / 50.1 / 1,009 | 15.7 | 1.79 |
| drift | dev | swing-yaw | 33.1 / 50.0 / 1,009 | 15.6 | 1.79 |
| drift | dev | oracle | 27.0 / 20.4 / 1,011 | 9.3 | 1.18 |
| drift | held-out | neutral | 21.2 / 36.3 / 576 | 12.3 | 1.59 |
| drift | held-out | control | 21.7 / 36.5 / 576 | 12.7 | 1.62 |
| drift | held-out | swing | 20.2 / 32.6 / 581 | 11.4 | 1.42 |
| drift | held-out | swing-yaw | 20.2 / 32.7 / 581 | 11.4 | 1.42 |
| drift | held-out | oracle | 9.9 / 14.7 / 573 | 6.0 | 0.82 |
| lossy | dev | neutral | 28.6 / 30.5 / 1,010 | 12.9 | 1.85 |
| lossy | dev | control = swing = swing-yaw | 30.1 / 31.7 / 920 | 12.9 | 1.82 |
| lossy | held-out | neutral | 18.3 / 26.4 / 688 | 10.9 | 1.88 |
| lossy | held-out | control = swing = swing-yaw | 21.2 / 26.7 / 688 | 12.3 | 2.20 |
| combined | dev | neutral | 78.5 / 100.2 / 834 | 59.0 | 7.69 |
| combined | dev | control | 59.8 / 95.3 / 930 | 36.0 | 4.96 |
| combined | dev | swing-yaw | 55.9 / 89.2 / 927 | 34.0 | 4.89 |
| combined | dev | oracle | 69.7 / 83.6 / 841 | 54.3 | 7.12 |
| combined | held-out | neutral | 58.5 / 103.9 / 705 | 38.7 | 5.61 |
| combined | held-out | control | 59.3 / 106.3 / 720 | 39.3 | 5.78 |
| combined | held-out | swing | 57.9 / 102.5 / 736 | 38.5 | 5.71 |
| combined | held-out | swing-yaw | 57.7 / 103.1 / 727 | 38.4 | 5.69 |
| combined | held-out | oracle | 43.9 / 77.5 / 733 | 25.7 | 4.41 |

`clean` is identical for every method (no error to correct). Availability equals control. The `oracle` rows in `combined` share the
neutral timeline, so compare oracle with neutral there.

Per-clip ankle RMS, `swing-yaw` against `control`, clips worse by more than 1 mm:

| Profile | Split | Worse | Worst | Better (> 1 mm) |
|---|---|---|---|---|
| noisy | dev / held-out | 4 / 1 | 22_03 +2.2 / 82_01 +2.8 | 0 / 0 |
| drift | dev | 4 of 39 | 127_14 +5.6 | 28 |
| drift | held-out | 3 of 10 | 06_08 +4.5 | 7 |
| combined | dev | 3 of 39 | 75_05 +7.3 | 25 |
| combined | held-out | 1 of 10 | 85_02 +1.3 | 6 |

Reproduce: `SlimePanda mocap-sim --all --profile all --calibration <value>`.

## Verdict

- `swing-yaw` removes the heading part of the `drift` error: ankle RMS 37.1 to 33.1 mm
  (dev) and 21.7 to 20.2 mm (held-out), p95 61.4 to 50.0 mm and 36.5 to 32.7 mm. It adds
  nothing for `noisy` (pure pose error) and nothing in `lossy` (no error to correct).
- It does not touch the main error. `oracle` shows what removing pose error and heading
  would give (`noisy` held-out 51.7 to 22.3 mm), and the pose error is unobservable
  without an external reference (see above).
- Held-out max ankle error rises slightly with the swing (drift 576 to 581 mm, combined
  720 to 727 mm against control; 705 against neutral). This fails the "no tail regression" rule. **The default stays `neutral`. `swing-yaw` is
  opt-in and experimental.** `swing` (axis tilt too) is no better than `swing-yaw` here
  because the sim's heading offset is pure yaw; prefer `swing-yaw`.
- A real wearer must do a clean leg swing. A bad swing is rejected by the dominance
  test, but amplitude, speed and axis purity in people are unmeasured.

## Risks and not checked

- Heading in the sim is a pure yaw offset, so the tilt-versus-yaw split is untested on
  real fusion output (magnetometer-free fusion yaw drift is slow but not a constant offset).
- The swing is generated as an ideal rigid leg motion about the lateral axis. Real swings
  have hip abduction and rotation, which would bias the axis. Not simulated.
- Hip and chest are not corrected, since they do not swing.
- No held-out clip was used for any choice. The 8 degree threshold, 1 s minimum, 0.5 s quiet
  time and 90% dominance were fixed before the first run and not tuned.
- Seed 1 only.

## Round 2: human posture and pose-independent calibration (not yet measured)

Owner feedback: people never stand in the assumed neutral, so imperfect posture is
the normal case. Branch `panda/calibration-2`.

### Posture model (`mocap-sim --posture`, `src/sim/posture.rs`)

This option replaces the 1 to 2 degree `neutral_deg` with one structured standing posture
per run. Values are degrees, 1 sigma. They are assumptions of the order reported for relaxed
standing (pelvic tilt of a few degrees, knees 0 to 10 degrees flexed, feet turned out about
5 to 10 degrees). No dataset was fitted.

| Segment | Draw |
|---|---|
| Pelvis | tilt N(0, 4), weight-shift roll N(0, 2.5), yaw N(0, 3) |
| Chest | pelvis plus flexion N(0, 4), roll N(0, 2), yaw N(0, 3) |
| Thigh | flexion N(2, 4), abduction +-N(2, 2.5) plus half the pelvis roll, axial rotation N(0, 4) |
| Knee | flexion U(0, 10); shin flexion is thigh flexion minus this |
| Shin | thigh axial rotation plus foot turn-out +-N(8, 4), outward |

### Methods (`--calibration`, all opt-in, `src/calibration.rs`)

- `axis`: no guided motion. During normal motion, the thigh-to-shin rotation increments
  between 20 ms samples give the knee hinge axis in each sensor's frame. This is a
  Seel-style dominant-axis fit; the dominant axis must hold more than 80% of the rotation
  energy. Each leg sensor is rotated so the hinge lies on the lateral axis. The correction is
  bounded to 12 degrees and fades in over 150 moving samples. It applies only when both
  the thigh and shin sensors of a leg have found a hinge.
- `knee`: `axis` plus the prior that the knee nearly reaches full extension. The 5th
  percentile of knee flexion is moved to 3 degrees by rotating the shin sensor about the
  hinge. The correction is bounded to 12 degrees and applies only when that percentile is
  within 25 degrees.
- `online`: `knee` plus background levelling. Whenever a leg is still for 100 ms, with the
  knee under 15 degrees and the thigh under 25 degrees from the hold, the mean of those
  stances pulls flexion and abduction towards vertical. It is bounded to 10 degrees and fades
  in over 150 stances. The report field `settle_s` is the time after scoring starts when the
  left-leg correction last changed by more than 0.5 degree per second.
- Headset reference: not implemented. `body::Anchors.head` exists, but the sim feeds no
  head anchor, and constraining the pelvis and torso needs a head-to-pelvis model that is
  not in this branch.

Statistics come from rotations since the neutral hold, and corrections are recomputed
from them each time, so a wrong correction cannot feed back into later estimates.

### Status

The code builds, and `fmt --check` and `clippy -D warnings` are clean. **Windows Code
Integrity now refuses every newly built binary (the app and the test executables) with
error 4551**: CodeIntegrity event 3077, policy `{0283ac0f-fff1-49ae-ada1-8a933130cad6}`,
"did not meet the Enterprise signing level". The block is not bypassed. No round 2
numbers exist yet, and the default stays `neutral`. When binaries are allowed again, run:

```powershell
foreach ($m in 'neutral','control','swing-yaw','axis','knee','online','oracle') {
  .\target\release\SlimePanda.exe mocap-sim --all --profile all --posture --calibration $m > "target\cal2\$m.json"
}
```

Then compare `swing-yaw` against `control` and the online methods against `neutral`.
Check the per-clip regressions on the crawl clips (111_03, 111_12) and the other unusual
clips before any default change.

## Measured: realistic posture (round 2)

GitHub Actions run [Study #3](https://github.com/justinpanda-design/Slime-panda/actions/runs/51506180989), branch `study/run-1`, Windows x64 release, seed 1. Raw output: `study-results` branch, `results/study/run-1/3/`.

Ankle error RMS / p95 / max in mm with `--posture` (human standing posture during calibration). Held-out = the ten untouched subjects.

| Profile | Split | neutral | axis | online | knee | oracle |
|---|---|---|---|---|---|---|
| clean | dev | 75.8 / 114.8 / 1,008 | **68.6** / 110.0 / 1,008 | 69.2 / 111.8 / 1,008 | 70.8 / 119.9 / 1,008 | 25.7 / 9.6 / 1,011 |
| clean | held-out | 91.9 / 130.0 / 607 | **78.8** / 121.5 / 607 | 78.0 / 132.0 / 594 | 71.6 / 140.4 / 607 | 7.1 / 7.6 / 601 |
| drift | dev | 75.4 / 120.1 / 1,017 | **65.6** / 108.8 / 1,015 | 69.1 / 124.0 / 1,016 | 72.9 / 130.1 / 1,015 | 27.0 / 20.4 / 1,011 |
| drift | held-out | 83.6 / 150.2 / 550 | **59.1** / 107.6 / 550 | 61.9 / 113.6 / 561 | 60.1 / 113.4 / 550 | 9.9 / 14.7 / 573 |
| noisy | held-out | 81.8 / 131.1 / 606 | 81.8 / 131.2 / 623 | 80.9 / 126.6 / 608 | 81.9 / 131.3 / 623 | 22.3 / 39.4 / 576 |
| combined | held-out | 92.1 / 156.2 / 720 | 92.0 / 156.3 / 720 | 91.6 / 156.5 / 723 | 91.9 / 156.7 / 720 | 43.9 / 77.5 / 733 |

Per-clip, held-out, clips whose ankle max got more than 5 mm worse than neutral:

| Method | clean | noisy | drift | lossy | combined |
|---|---|---|---|---|---|
| axis | 0 | 1 (104_01 +17.6) | 0 | 1 (91_01 +9.9) | 0 |
| online | 1 (90_01 +23.6) | 0 | 1 (104_01 +10.6) | 2 (115_01 +33.7) | 0 |
| knee | 2 (90_01 +62.8) | 1 (+17.6) | 1 (+20.1) | 3 (115_01 +74.0) | 0 |

**Findings.** Realistic posture makes neutral calibration about 3x worse than the earlier 1-2 degree profile (clean held-out 7.1 -> 91.9 mm with perfect calibration as the floor). `axis` (knee joint axis from walking) is the best method: drift held-out RMS 83.6 -> 59.1 mm and p95 150 -> 108 mm, clean 91.9 -> 78.8 mm. It gives nothing under sensor noise, because noise hides the hinge axis, and it makes two held-out clips' worst case worse under noise or loss. **Verdict:** not the default yet. Next step: only apply the axis estimate when its fit quality is good, and fall back to neutral otherwise.

### xis-gated (opt-in quality gate, not yet measured)

Study measured xis cutting held-out drift ankle RMS 83.6 -> 59.1 mm but worsening clips under noise (104_01 +17.6 mm) and loss (91_01 +9.9 mm), because noise hides the hinge axis. `--calibration axis-gated` is `axis` with a fit-quality gate: a leg's thigh and shin hinge fits must each hold at least 95% of the rotation energy on the dominant axis (`axis` accepts 80%) over at least 300 samples (`axis`: 10), else that leg stays neutral. Noise and loss lower both numbers, so those clips should fall back. The thresholds (95% energy, 300 samples) are first guesses set before any run; they have not been fitted to any clips. Re-fit them on the development split only, never on held-out clips. `axis` is unchanged. The Study workflow calibration loop includes `axis-gated`; its result must be read from CI.


## Measured: axis-gated

GitHub Actions [Study #8](https://github.com/justinpanda-design/Slime-panda/actions/runs/51524729751), seed 1, realistic posture. Raw output: `study-results` branch, `results/study/run-1/8/`.

Held-out ankle RMS / p95 / max in mm:

| Profile | neutral | axis | axis-gated |
|---|---|---|---|
| clean | 91.9 / 130.0 / 607 | 78.8 / 121.5 / 607 | 86.9 / 128.5 / 607 |
| drift | 83.6 / 150.2 / 550 | 59.1 / 107.6 / 550 | 74.3 / 142.5 / 550 |
| noisy | 81.8 / 131.1 / 606 | 81.8 / 131.2 / 623 | 81.8 / 131.1 / 606 |
| lossy | 85.2 / 129.1 / 641 | 76.3 / 116.6 / 641 | 85.2 / 129.1 / 641 |
| combined | 92.1 / 156.2 / 720 | 92.0 / 156.3 / 720 | 92.1 / 156.2 / 720 |

Clips whose ankle max got more than 5 mm worse than neutral, across all five profiles: `axis` 15 (development 13, held-out 2, worst +111 mm); `axis-gated` **0** on both splits.

**Verdict:** `axis-gated` is the first calibration change that passes the no-tail-harm rule. It keeps about 40% of the `axis` gain under drift (83.6 -> 74.3 mm held-out) and falls back to neutral under noise and loss, exactly where `axis` caused harm. It is the recommended calibration. The live server still calibrates from the neutral pose only: using it needs a short guided walk after the neutral hold, which is not built yet. The 95% / 300-sample thresholds are still first guesses; fitting them on the development split may recover more of the gain.
