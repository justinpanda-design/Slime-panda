# Six-board mounting validation

Run the three test-only experiments from the repository root:

```powershell
.\dev.cmd test --offline --bin SlimePanda skeleton::mount -- --nocapture --test-threads=1
.\dev.cmd test --offline --release --bin SlimePanda skeleton::mount -- --nocapture --test-threads=1
```

**Execution status:** The debug Rust tests passed. Windows Application
Control blocked the release test executable (4551).

## Fixture and scoring

Each case starts fresh. Six synchronized boards (hip, chest, thighs and
shins) send sensor 0 through `Board::ingest`, `snapshot` and `Solver::step`
at 100 Hz from 0 through 2.60 s. The solver uses synthetic world axes,
default dimensions and no anchors. After a 500 ms hold, motion starts at
600 ms. A two-second squared sine pulse turns the pelvis 65°, pitches the
chest relative to it by −20°, raises the thighs 55° and 25°, rolls the left
thigh 12° and bends the knees 80° and 40° at the peak.

Every sample from 500 ms must track all six inputs without reported issues.
The score covers 151 samples from 1.10 through 2.60 s in every case:
3D RMS error of the left ankle relative to the left hip, and peak absolute
left knee flexion error. The reference sums two 440 mm downward vectors
rotated by the prescribed thigh and shin poses. Subtracting the hip removes
floor placement from the comparison.

Fixed board rotations multiply the bone pose on the right, so the same
mount cancels in `reading * inverse(rest)`. A 20° world heading bias on the
left thigh multiplies on the left and changes the apparent axis of motion.
The imperfect hold starts with the left thigh pitched 10° and straightens
from 500 to 600 ms. Stillness alone cannot establish anatomical neutral.

## Detector comparison

Before solver filtering or knee projection, rotate each segment's X axis
by its reading relative to the 500 ms sample. Compare the thigh and shin
axes on each side. The baseline flags any angle over 10°; the alternative
requires ten consecutive samples over 10° (90 ms between first and tenth).
Neither uses the fault time or reference motion. The right leg must never
cross the threshold. Both detectors are observational only.

Independent vector calculations for the prescribed rotations gave the
following results **without solver filtering or prediction**. These are
geometry checks, separate from the Rust test measurements below.

| Left-side case | Ankle RMS (mm) | Peak knee error (°) | First / sustained flag (ms from start) |
|---|---:|---:|---|
| Aligned or fixed mounts | 0 | 0 | — / — |
| Bent neutral | 87.2 | 10.0 | — / — |
| Fixed heading bias | 161.1 | 2.8 | 1120 / 1210 |
| Persistent thigh roll +18° at 1100 ms | 221.8 | 1.4 | 1100 / 1190 |
| Persistent shin pitch −15° at 1100 ms | 114.9 | 15.0 | — / — |
| Sinusoidal roll jitter up to 0.8° per board | 9.8 | <0.1 | — / — |
| Three-sample thigh roll +18° at 1100 ms | 33.9 | 1.4 | 1100 / — |

Persistence suppresses the brief disturbance. A fixed heading difference
still triggers a false alarm for displacement, and rotation about the
hinge can change knee flexion without changing either hinge axis. These
cases rule out using this signal alone to identify a slipped board or
trigger automatic recalibration. Thresholds are fixture choices. No
physical accuracy, false-positive rate or hardware latency was measured.

## Debug solver results

The third detector flags any change greater than 10° between successive
raw readings from the same board, spaced 10 ms apart. The test compares
it with the two hinge-axis detectors. Results include filtering and
prediction. Times are measured from the start of the fixture.

| Case | Ankle RMS mm | Peak knee error ° | First jump ms |
|---|---:|---:|---:|
| Aligned or fixed mounts | 1.28 | 0.35 | — |
| Bent neutral | 87.17 | 10.35 | — |
| Fixed heading bias | 161.04 | 2.97 | — |
| Persistent thigh roll | 222.00 | 1.75 | 1100 |
| Abrupt shin pitch | 115.14 | 16.26 | 1100 |
| Roll jitter | 5.62 | 0.45 | — |
| Three-sample thigh roll | 34.62 | 1.75 | 1100 |
| Shin slip of 15° over 300 ms | 107.18 | 15.22 | — |
| Additional real flexion of 15° over 50 ms | 1.82 | 1.49 | — |

The jump rule caught the abrupt shin rotation but also the transient roll.
All three missed gradual hinge slip. In a paired control the slipped
sensor and a genuinely bending leg give equal rotations at every sample
of the ramp. A second independent observation or verified neutral pose
is needed before attributing that mismatch to a mount.
