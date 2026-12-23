# Six-board mounting validation

Run the test-only experiments from the repository root:

```powershell
.\dev.cmd test --offline --bin SlimePanda skeleton::mount -- --nocapture --test-threads=1
.\dev.cmd test --offline --release --bin SlimePanda skeleton::mount -- --nocapture --test-threads=1
```

**Execution status:** All nine debug mounting tests passed. Windows
Application Control blocked an earlier release test executable (4551).
The repeated-hold experiment was tested in debug only.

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

## Competing diagnostic: confirmed repeat of neutral

`mount/repeat.rs` compares raw synthetic readings from 0–500 ms and
2600–3100 ms. It extends the final pose into a second hold without
changing the solver scoring interval. Both holds require an external
confirmation flag. Stillness never supplies that confirmation. Each hold
must provide 51 synchronized samples per board at 100 Hz and pass the
existing `Motion::calibrate` stillness and readiness checks. An unconfirmed
return, movement during the slip ramp, or even one missing reading on any
board in either window gives **no verdict**.

At matching sample indices, compute `inverse(hip) * board` in each hold
and measure the angle between those two rotations. Flag a board if its
median angle exceeds 5° (an experimental threshold). This uses the full
orientation, including twist about the limb. A shared world rotation
cancels. A shifted hip reference can make several boards look different.

| Synthetic condition | Repeat result |
|---|---|
| Fixed mounts, fixed heading bias, or resolved brief roll | 0° on every board |
| Initial thigh pitched 10°, straight return | Left thigh 10° |
| Gradual shin slip retained on return | Left shin 15° |
| Unchanged mount, return with 15° knee bend incorrectly confirmed | Identical readings to retained slip |
| Same 10° thigh bend in both holds | No flag |
| Shared 60° turn | No flag |
| Shared turn plus 12° axial shin twist | Left shin 12° despite unchanged downward direction |
| Shared turn with 0.8° roll jitter and alternating shin quaternion signs | No flag |
| Shared turn with jitter and 12° twist | Left shin flagged |

The repeat catches two discrepancies missed by all three motion detectors,
but only after the second hold finishes at 3.10 s. It cannot date the
change, verify anatomical neutral, or distinguish strap motion from a
different posture or sensor drift. A consistent result can coexist with
substantial tracking error, as the heading case shows. These tests model
confirmation and missing samples directly; they do not exercise a user
interface, packet loss recovery, hardware, or automatic correction.

## Seeded returns: hip versus peer median

`mount/repeat/trials.rs` computes the same temporal median for all 15
board pairs. Each board, including the hip, is flagged if the median of
its five pair scores exceeds 5°: at least three peers must disagree with
it. Both methods use the same confirmed holds and validity checks.

Each condition replays 240 draws from seed `0x511e2026`. Each board has
a fixed Y-X-Z mount (uniform angles within ±180°, ±90°, ±180°), fixed
world yaw bias within ±20°, and 0.4° sinusoidal roll jitter. The return
adds a shared yaw within ±180°, independent world yaw offsets (drift
between holds), and independent posture errors about random axes. Drift
and posture angles are uniform within the stated ± bounds. These are
stationary segment offsets without joint constraints. Slip rotates one
mount about a random bone-space axis, with 40 trials per target board
per slip condition. All 2,160 hold pairs passed the gates.

Entries are **hip baseline / peer median**. A miss means the slipped
board was unflagged. A false trial has at least one unchanged mount
flagged, even if the target was also detected. Controls use all 240
draws. Slip rows below use the 200 non-hip targets so both methods can
score the target. The peer method also checks the unchanged hip.

| Drift / posture (°) | Slip (°) | Misses | False trials | False board flags |
|---|---:|---:|---:|---:|
| 0 / 0 | 0 | — | 0 / 0 | 0 / 0 |
| 0 / 0 | 6 or 12 (each) | 0 / 0 | 0 / 0 | 0 / 0 |
| 2 / 2 | 0 | — | 10 / 2 | 13 / 2 |
| 2 / 2 | 6 | 30 / 16 | 7 / 4 | 9 / 4 |
| 2 / 2 | 12 | 0 / 0 | 7 / 5 | 9 / 5 |
| 5 / 4 | 0 | — | 203 / 192 | 496 / 451 |
| 5 / 4 | 6 | 38 / 24 | 155 / 164 | 317 / 401 |
| 5 / 4 | 12 | 3 / 0 | 155 / 166 | 317 / 446 |

For **hip slips** the baseline cannot flag the target. Each condition
has 40 trials and 200 unchanged boards for both methods.

| Drift / posture (°) | Slip (°) | Peer misses | False trials | False board flags |
|---|---:|---:|---:|---:|
| 0 / 0 | 6 or 12 (each) | 0 | 40 / 0 | 200 / 0 |
| 2 / 2 | 6 | 6 | 38 / 0 | 163 / 0 |
| 2 / 2 | 12 | 0 | 40 / 0 | 200 / 0 |
| 5 / 4 | 6 | 4 | 39 / 31 | 158 / 87 |
| 5 / 4 | 12 | 0 | 40 / 32 | 197 / 95 |

The peer median isolated a single shifted hip in clean returns. At
5° drift and 4° posture bounds it flagged unchanged mounts in 80% of
controls and produced more false trials than the baseline for non-hip
slips. A separate test rotates three boards together by 12°: each group
disagrees with three peers, so all six flag. These synthetic counts
depend on the chosen error distributions and threshold. Neither method
can establish the cause of a disagreement.
