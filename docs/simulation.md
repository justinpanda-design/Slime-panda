# Simulated space (`mocap-sim`)

`SlimePanda mocap-sim` drives the whole offline pipeline from public CMU
motion capture faster than real time. Everything runs in virtual time at the
solver's 2 ms tick: no sockets, no sleeping, no wall clock in any result.
A run is deterministic for a given clip, profile and `--seed`.

```text
CMU BVH (120 Hz) -> segment truth at the six mount points
  -> virtual IMU (fusion output quaternion)   src/sim/imu.rs
  -> SlimeVR UDP datagram (type 100 bundle holding type 17)   src/sim/wire.rs
  -> virtual network per board (latency, jitter, loss, reorder)   src/sim/net.rs
  -> panda_protocol::decode -> tracking::Board -> skeleton::Solver -> body::solve
  -> score against mocap truth   src/sim/run.rs, score.rs
```

The BVH loader and retargeting are `cmu::load` (the same code as `cmu-check`,
now split into a shared `walk`). The tracking, calibration, filtering and body
solver are the production code with default settings. The simulator changes
none of their behavior.

## Usage

```powershell
$app = '.\target\release\SlimePanda.exe'
& $app mocap-sim target\cmu-validation\02_01.bvh --profile combined --seed 7
& $app mocap-sim --all --profile all --speed > target\sim\baseline.json
```

| Option | Meaning |
|---|---|
| `<clip.bvh>` or `--all` | One clip, or every `.bvh` in `--dir` (default `target/cmu-validation`). |
| `--profile` | `clean`, `noisy`, `drift`, `lossy`, `combined`, or `all`. Default `clean`. |
| `--seed` | Default 1. Streams are derived from seed, clip name, profile, board and role. |
| `--speed` | Adds `speed` (virtual seconds, wall seconds, speedup). Omit it for byte-identical JSON. |

Output is JSON: `runs` (one entry per clip and profile), `aggregate` (pooled
per profile and split) and optional `speed`. Unscored quantities are `null`.

## Timeline and scoring

Every run has a 2 s neutral hold (calibration), a 0.5 s approach to the first
frame and then the clip, with spherical interpolation to 500 Hz. Scoring starts
with the clip at 2.5 s. The hold is longer than the 0.5 s in `cmu-check` so a lossy
network can still complete calibration. Segment order: hip, chest, left and
right thigh and shin. Hip and chest both use the BVH root, as in `cmu-check`.
Boards send at 100 Hz, each with its own start phase when a profile staggers them.

A tick counts as available when the solver reports `tracking` with no input
issues, the rule used by the existing stress tests. Only available ticks are
scored. Errors are hip-relative, which is all the solver can observe without
anchors:

- `ankle_mm`, `knee_mm`: 3D distance to the unconstrained mocap legs (two 44 cm
  links), pooled over both legs. This is the convention in `pose-validation.md`.
- `knee_angle_deg`: absolute difference from the solver's own knee projection of
  the true bone directions (0 to 155 degrees).
- `reference_floor_ankle_rms_mm`: the same solver fed the exact mocap rotations.
  It is the cost of the body model alone, mainly the knee limit on clips with
  reverse bends such as the crawls (111_03, 111_12). Compare it with the profile
  rows before blaming the sensors.
- `availability`, `outages.max_recovery_ms`: a recovery is the time from the first
  unavailable tick to the next available one. An outage still open at the end
  is counted in `unrecovered`.
- `p95` is exact nearest rank over all scored samples.

## Profiles (assumptions, not measurements)

No ICM-45686 or on-device fusion data informed these values. They are plausible
stress levels. Change them in `src/sim/profile.rs` and keep the held-out clips
out of any tuning.

| Profile | IMU | Network |
|---|---|---|
| clean | exact | 2 ms fixed |
| noisy | white 0.15 deg/axis, soft-tissue wobble 0.6 deg (OU, 40 ms, scaled up to 3x with segment speed), 15-bit quantization, mount 5 deg, calibration-pose error 2 deg, 0-10 ms start stagger | 3 ms + exp(1 ms) jitter |
| drift | gyro bias 0.04 deg/s (initial, 1 sigma) with 0.004 deg/s/sqrt(s) random walk, integrated into world-Y yaw drift, 3 deg per-board heading offset, 1 deg calibration-pose error, stagger | 3 ms + exp(1 ms) |
| lossy | exact | 5 ms + exp(4 ms) jitter, 3% i.i.d. loss, burst loss (enter 0.2%, leave 10% per packet), 2% reordered by up to 30 ms, stagger |
| combined | noisy + drift terms, 15 ms fusion lag | lossy |

The IMU output is `Ry(heading + drift) * segment(t - lag) * wobble * white * mount`.

**A fixed body-frame mount rotation cancels exactly** in neutral calibration
(`q * neutral^-1`), so `mount_deg` alone changes nothing. A unit test pins this.
What does not cancel is a calibration pose that is not the assumed neutral, and a
per-board world heading offset (the solver assumes a common heading). Those two
terms carry the "mount" error in the profiles. This matches
`docs/mount-validation.md`.

## Baseline (seed 1, all 49 clips, all profiles)

Pooled over clips by tick, so long clips weigh more. Development and held-out
subjects (the ten in `cmu::HOLDOUT`, defined in `pose-validation.md`) are reported
separately and never mixed. Nothing here was tuned on either group; the profile
values were fixed before the first full run.

| Profile | Split | Clips | Scored ticks | Availability | Ankle RMS / p95 / max (mm) | Knee RMS / p95 / max (mm) | Knee angle RMS / p95 / max (deg) | Worst recovery (ms) | Clips unrecovered at end |
|---|---|---:|---:|---:|---|---|---|---:|---:|
| clean | development | 39 | 224,003 | 100.00% | 25.75 / 9.57 / 1,010.6 | 6.66 / 5.36 / 845.9 | 0.85 / 0.85 / 155.0 | n/a | 0 |
| clean | held_out | 10 | 51,760 | 100.00% | 7.13 / 7.59 / 601.1 | 4.16 / 4.57 / 380.3 | 0.58 / 0.84 / 75.7 | n/a | 0 |
| noisy | development | 39 | 224,003 | 100.00% | 45.45 / 68.60 / 1,018.1 | 25.46 / 42.29 / 858.3 | 3.44 / 6.34 / 155.0 | n/a | 0 |
| noisy | held_out | 10 | 51,760 | 100.00% | 51.73 / 94.00 / 580.9 | 31.98 / 53.02 / 340.0 | 3.40 / 6.01 / 75.7 | n/a | 0 |
| drift | development | 39 | 224,003 | 100.00% | 37.09 / 61.64 / 1,010.1 | 18.44 / 37.92 / 846.4 | 2.01 / 3.72 / 155.0 | n/a | 0 |
| drift | held_out | 10 | 51,760 | 100.00% | 21.24 / 36.31 / 576.3 | 12.26 / 20.77 / 382.5 | 1.59 / 2.67 / 63.6 | n/a | 0 |
| lossy | development | 39 | 224,003 | 94.81% | 28.58 / 30.54 / 1,010.1 | 12.89 / 17.71 / 848.4 | 1.85 / 3.00 / 155.0 | 632 | 3 |
| lossy | held_out | 10 | 51,760 | 95.38% | 18.31 / 26.45 / 688.4 | 10.88 / 15.50 / 414.2 | 1.88 / 3.26 / 77.6 | 378 | 0 |
| combined | development | 39 | 224,003 | 93.88% | 78.55 / 100.23 / 833.5 | 59.02 / 64.90 / 848.4 | 7.69 / 10.22 / 141.8 | 2,826 | 2 |
| combined | held_out | 10 | 51,760 | 94.32% | 58.50 / 103.92 / 705.2 | 38.67 / 71.00 / 445.4 | 5.61 / 11.19 / 87.4 | 318 | 0 |

Per held-out clip, ankle RMS in mm (availability). `Floor` is the body-model-only
ankle RMS. `82_01` has 38 scored ticks, too few to say anything about loss.
`104_01` has orientation discontinuities (see `pose-validation.md`).

| Held-out clip | Ticks | Floor | Clean | Noisy | Drift | Lossy | Combined |
|---|---:|---:|---:|---:|---:|---:|---:|
| 06_08 | 1421 | 0.01 | 4.6 (100%) | 31.2 (100%) | 25.2 (100%) | 14.6 (100%) | 71.9 (95%) |
| 09_12 | 7988 | 0.01 | 4.3 (100%) | 36.3 (100%) | 22.1 (100%) | 15.2 (95%) | 46.2 (95%) |
| 104_01 | 1601 | 0.44 | 34.2 (100%) | 62.3 (100%) | 44.9 (100%) | 60.1 (99%) | 118.9 (95%) |
| 115_01 | 1951 | 0.00 | 2.4 (100%) | 50.2 (100%) | 30.3 (100%) | 4.2 (97%) | 44.7 (94%) |
| 118_01 | 2971 | 0.00 | 2.2 (100%) | 45.5 (100%) | 21.5 (100%) | 4.5 (95%) | 47.2 (89%) |
| 125_01 | 17734 | 0.01 | 2.8 (100%) | 44.1 (100%) | 10.8 (100%) | 14.7 (94%) | 46.8 (95%) |
| 82_01 | 38 | 0.00 | 2.7 (100%) | 33.1 (100%) | 25.5 (100%) | 3.0 (100%) | 52.0 (39%) |
| 85_02 | 3371 | 0.06 | 6.3 (100%) | 38.4 (100%) | 21.5 (100%) | 27.0 (98%) | 83.2 (93%) |
| 90_01 | 3284 | 0.01 | 6.0 (100%) | 27.9 (100%) | 29.3 (100%) | 16.9 (94%) | 65.1 (96%) |
| 91_01 | 11401 | 0.02 | 3.8 (100%) | 76.8 (100%) | 22.3 (100%) | 12.8 (96%) | 61.5 (95%) |

### Speed

`--all --profile all` ran 245 runs (3,370 virtual seconds) in 8.25 wall seconds
on the development machine, single thread, release build: **408x faster than real
time**. Loading the 49 BVH files took a further 0.17 s. A single 27 s clip with
five profiles gave 595x. Speed depends on the machine and is not part of the
deterministic output. Reproduce with `--speed`.

Reading the table: the noisy and drift ankle errors are dominated by the 1 to 2
degree calibration-pose error (2 degrees at the 0.88 m leg is about 30 mm), not by
white noise. Worst recoveries come from burst loss: a tracker silent for 100 ms
expires and the solver waits for fresh, recovering samples.

## Tests

`cargo test --bin SlimePanda sim::` has seven data-free tests (wire round trip
through `panda_protocol::decode`, clean accuracy, byte-identical reruns per
profile, mount cancellation versus heading offset, imperfections raise error or
loss, link causality, bad input). One test is `#[ignore]`: it needs all 49 pinned
clips and fails if any is missing, if a held-out clip is absent, if a rerun
differs, or if speedup is not above 1.

```powershell
.\dev.cmd test --release --offline --locked --bin SlimePanda corpus_baseline -- --ignored
```

## Limits

- BVH retargeting is not IMU data. Each "sensor" is the retargeted bone
  direction plus synthetic error. Real tracker mounting, soft tissue, magnetic
  disturbance and fusion behavior are unmeasured.
- The noise, drift, wobble, lag and network models are assumptions. Wobble is
  independent per sensor; real tissue motion is correlated with the movement.
- Feet are not simulated (six boards, as `cmu-check`). Inferred feet are never
  measured trackers. The BVH foot channels are not used.
- No packet duplication, handshake, battery, ping or sensor-status traffic, and no
  clock offset between board and server.
- Hip and chest share one truth rotation. Hip-relative errors only; there is no
  world position, anchor or head tracking.
- The 2 s hold with a still wearer is kinder than real calibration.
- Clips shorter than a second (for example `82_01`) give availability numbers
  with little meaning.
- Truth for the knee-position scores ignores the solver's 0 to 155 degree limit,
  as `cmu-check` does. Read `reference_floor_ankle_rms_mm` alongside.
