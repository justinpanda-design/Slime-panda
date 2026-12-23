# Held-out pose validation

Run `cargo test --offline --locked --bin SlimePanda body::pose_validation`
or use `.\dev.cmd test --offline --locked --bin SlimePanda body::pose_validation`
on Windows. The fixtures in `src/body/pose_validation.rs` are fixed synthetic
cases separate from the stance and soak motions. No solver parameters were
tuned on them.

| Pose | Left / right knee flexion | Prescribed support |
| --- | --- | --- |
| High step | 133° / 31° | Right ankle at nominal height, toes raised |
| Lunge | 59° / 142° | Left toe |
| Deep crouch | 154° / 122° | Right toe |

Each pose runs with three sets of body proportions, headings of −179°, 37°
and 183°, and two placement modes (54 cases). Every case uses all 13
orientations. Thigh and shin lengths differ within each body. The legs turn
and roll independently, the arms reach in different directions, and the
head, chest and pelvis have distinct pitches.

The reference rotates displacements with scalar sines and cosines. It uses
the mean pitch for the lower spine because the torso shares a heading.
Knee flexion comes directly from the prescribed pitch difference. A
preselected support point determines height. No solver output, quaternion
rotation or search for the lowest joint enters the reference.

With no anchors, the test checks ground clearance at both toes and below
both ankles. With anchors, reference head and hand positions are translated
by (1.2, 0.23, −0.7) metres. The same translation must reach the entire
skeleton, including the support foot. Each of 18 joint positions must have
3D error below 1e−9 m and each knee angle error below 1e−8°. These are
numerical regression tolerances for ideal inputs.

## Limits demonstrated

- With only six torso and leg sensors in the lunge, the inferred level foot
  loses over 50 mm of toe-supported pelvis height.
- Adding head orientation and a head target biased 120 mm downward moves
  both ankles with the target. The inferred left toe ends over 50 mm below
  the floor. The head anchor takes precedence over floor placement.
- With accurate head position and both shins configured 40 mm too short,
  both ankles and toes miss by 40 mm in 3D. The supporting ankle floats
  over 35 mm above its expected height.

These tests call `body::solve` directly. They cover static geometry under
the model's hinge assumptions. They bypass calibration, filtering, packet
timing and hardware, and cannot establish physical tracking accuracy.

## Public motion capture

`cmu-check <file.bvh>` reads one local file from Bruce Hahne's 2010
[MotionBuilder conversion](https://github.com/una-dinosauria/cmu-mocap/blob/09a07f54f3bbb58797325f009282d0b2048a2871/READMEFIRST.txt).
The data used in this project was obtained from mocap.cs.cmu.edu. The
database was created with funding from NSF EIA-0196217. The converter
places no additional restrictions on use. The clips are excluded from Git.

To repeat the corpus test, place the eight files below from the
[pinned mirror](https://github.com/una-dinosauria/cmu-mocap/tree/09a07f54f3bbb58797325f009282d0b2048a2871/data)
in `target/cmu-validation/`, using the original filenames (e.g.
`002/02_01.bvh` becomes `target/cmu-validation/02_01.bvh`). Run:

```powershell
.\dev.cmd test --locked --release --bin SlimePanda public_motion_corpus -- --ignored --nocapture
```

Only this conversion's leg hierarchy and 96-column motion rows are
supported. The reader caps input at 32 MiB and 100,000 frames, skips
the added T-pose and uses ZYX joint rotations. An initial conversion
rotated world space alone, reversing knee flexion. A known 60° bend
regression caught this. Both world and local axes now convert from
forward +Z to −Z.

The reference sums the two rotated BVH bone directions at 440 mm each.
For the solver each orientation maps local down onto the BVH bone offset.
The hip follows the thigh to isolate the hinge. Both legs are scored
individually against the corresponding hip-relative reference. The
unconstrained control reproduces that reference by construction. The
corruption trial adds +5° world yaw to the shin alone.

| Clip | Scored frames | Previous RMS | Current RMS | Wider hinge RMS | Current with yaw | 5° swing with yaw |
|---|---:|---:|---:|---:|---:|---:|
| 02_01 Walk | 343 | <0.001 | <0.001 | <0.001 | 3.06 | 18.45 |
| 36_02 Walk and turn | 4,273 | <0.001 | <0.001 | <0.001 | 1.96 | 15.11 |
| 23_03 Kneel | 812 | <0.001 | <0.001 | <0.001 | 6.71 | 26.01 |
| 22_03 Sit | 812 | <0.001 | <0.001 | <0.001 | 3.84 | 5.76 |
| 69_70 Squat and lift | 1,044 | 15.78 | 15.78 | 1.16 | 15.95 | 20.71 |
| 111_03 Crawl | 1,524 | 202.10 | 112.09 | 95.73 | 112.45 | 109.11 |
| 113_08 Lie down and rise | 1,845 | 3.47 | 3.47 | <0.001 | 12.51 | 28.90 |
| 141_32 Cross legs | 888 | 22.93 | 22.93 | 9.57 | 24.36 | 17.09 |

All errors are millimetres. The previous signed clamp forced every
negative bend to zero. The new projection picks the nearest endpoint
of the 0–155° arc, changing 180 leg observations in the crawl and none
elsewhere. This removes the discontinuity at ±180° but leaves a tie at
−102.5° for severely inconsistent orientations. Peak crawl error remains
486.86 mm. Neither the recording nor the conversion establishes whether
the unusual reverse bends reflect the actor's anatomy.

Two alternatives remain diagnostic: a −5° to 165° hinge, and up to 5°
of swing toward the unconstrained shin. The wider hinge permits
hyperextension, while swing admits lateral error under drift. The clips
exercise motion outside our synthetic generator; the reference and
virtual sensor inputs share BVH rotations. Small errors show agreement
with the converted skeleton. These are not end-to-end accuracy numbers.

## Axis continuity and adaptive flexion

The expanded corpus adds `133_01`, `133_02`, `111_12`, `114_16`,
`143_18`, `10_01`, `49_06`, `75_16`, `22_14` and `69_71` from the
same mirror. Both corpus tests passed in debug, covering 22,098 frames.
Run `.\dev.cmd test --locked --bin SlimePanda motion_corpus -- --ignored --nocapture`.
The reader requires 120 Hz because the detector uses per-frame changes.

Four transitions in the left leg of `111_03` reverse the apparent bend.
Both bone frames turn about 180° around their long axes while bone
directions change little. The causal preview toggles the thigh's axis
convention only when both orientations are within 20° of such a flip,
both bends exceed 20° in magnitude and their signed sum is within 15°
of zero. If both orientations instead jump over 60°, the preview resets
deep-flexion history and chooses the reversed convention only for an
apparent bend below −20°. All frames remain in the score. `111_12` had
two such interruptions in addition to four paired flips. This clip
informed the reset rule, so it is a development case.

The adaptive preview also increases the 155° cap by up to 10°. Its
evidence counter rises by one to a maximum of ten for bends of 145–175°
with less than 5° lateral deviation and falls by two otherwise. Each
count above five permits 2° extra when the current sample also qualifies.
The lower bound stays at 0°. No reference positions enter either preview.

| Clip | Current | Axis continuity | Adaptive | Current + yaw | Adaptive + yaw |
|---|---:|---:|---:|---:|---:|
| 111_03 Crawl | 112.09 | 5.59 | <0.001 | 112.45 | 10.05 |
| 111_12 Lie down | 87.61 | 0.009 | <0.001 | 88.30 | 11.85 |
| 133_01 Walk and crawl | 0.028 | 0.028 | 0.028 | 7.29 | 7.29 |
| 133_02 Walk and crawl | 0.028 | 0.028 | 0.028 | 6.90 | 6.90 |
| 22_14 Alternating squats | 10.21 | 10.21 | <0.001 | 10.38 | 2.17 |
| 69_71 Squat and lift | 13.39 | 13.39 | 1.19 | 13.63 | 3.41 |
| 141_32 Cross legs | 22.93 | 22.93 | 22.93 | 24.36 | 24.36 |

Values are hip-relative ankle RMS in mm. Yaw is the same +5° shin
disturbance as above. An independent rotation-matrix calculation in the
original +Z coordinate system agreed within 0.002 mm on eight selected
clips. An earlier PowerShell calculation using an unavailable `Math.Clamp`
was discarded. The two subject 111 clips account for all paired flips.
This evidence concerns BVH coordinate conventions. A flip missed during
an outage could leave the preview on the wrong branch indefinitely.
Neither preview changes live tracking or the solver's anatomical limits.

## Six-board motion replay

The third corpus test reuses `141_32` and adds `75_05`, `127_13`,
`127_14`, `141_30`, `141_31`, `141_33`, `141_34`, `05_11` and `69_42`
from the pinned mirror. Run all three with:

```powershell
.\dev.cmd test --release --locked --bin SlimePanda motion_corpus -- --ignored --nocapture --test-threads=1
```

`cmu-check` now includes `six_board` for each clip. The 27 distinct
clips contain 31,201 scored frames, yielding 129,910 distinct 2 ms
ticks across clips. The fixture calibrates at identity for 500 ms and
approaches the first pose over another 500 ms before scoring. Root
rotation supplies both hip and chest; the other four boards use the
retargeted leg rotations. Separate spherical interpolations at 500 Hz
generate the reference; only every fifth tick reaches board ingestion.
Interpolation can move a joint out of plane between recorded frames.
`instant` applies the full body constraints at every tick. `filtered`
includes 100 Hz sampling, board state, calibration, filtering and
prediction. All distances below are relative to the corresponding hip.
There are no physical sensors, anchors, transport or foot orientations.

### Apparent knee extension

The isolated `extension` comparison shares apparent backward bend between
the links while retaining zero minimum flexion. `shared` rotates the
thigh through half the excess angle; `bounded` caps that change at 2.5°.
For planar unit link directions t and s, `balanced` aligns a straight
leg with 3t + 2s to minimize summed squared knee and ankle displacement.
Each correction tapers between 12° and 20° excess and between 2° and 6°
lateral deviation. These are development choices. On `141_32`, isolated
ankle/knee RMS (mm) was 22.93/0.00 initially, 0.87/11.48 shared,
9.59/7.42 bounded and 4.67/9.18 balanced. The extra `shin_pitch_5deg`
trial rotates each shin around local X. On `141_30` this raised balanced
ankle RMS to 36.92 mm compared with 35.79 mm using the same biased input
without correction.

The six-board `balanced` path adjusts only the incoming thigh before
filtering. `continuous` separately tests paired axis correction on
incoming packets, with no change to the knee limit. On `111_03` continuity
reduced ankle RMS from 113.50 to 20.84 mm; on `111_12` from 88.39 to
12.08 mm. Peaks remained 165.87 and 547.57 mm respectively.

| Clip | Filtered ankle / knee | Balanced ankle / knee | Stress baseline ankle / knee | Stress balanced ankle / knee |
|---|---:|---:|---:|---:|
| 141_32 | 24.53 / 4.79 | 9.22 / 10.24 | 40.33 / 6.18 | 33.70 / 12.65 |
| 141_33 | 24.79 / 4.39 | 9.00 / 9.87 | 35.24 / 5.97 | 28.05 / 12.47 |
| 141_34 | 29.91 / 7.47 | 12.46 / 13.22 | 39.73 / 8.33 | 28.95 / 14.47 |
| 75_05 | 10.84 / 7.02 | 10.84 / 7.02 | 26.86 / 7.94 | 26.86 / 7.94 |
| 49_06 | 8.93 / 5.06 | 8.93 / 5.06 | 29.20 / 6.33 | 29.67 / 6.82 |

Values are RMS in mm. The largest improvements cluster in subject 141.
On other subjects the correction can introduce errors or have no effect.
No automatic adjustment is enabled.

### Combined faults

The `stress` pair adds 0.6° sinusoidal roll on each board (7–12 Hz),
5° left shin slip over 200–500 ms, left shin yaw drift reaching 4° at
2 s, and missing left shin packets during 600–800 ms of every 2 s.
The adjustment skips that leg during gaps. Both paths must agree on
availability. A tick requires six tracking inputs with no reported
issues; `clean_matched` scores the clean baseline at those same times.
The pair scored 121,918 ticks and withheld 7,992. Both legs count at each
scored tick. These are solver availability rules, separate from bridge
publication. The fixed timing exercises one phase per clip.

An additional synthetic control bends a knee by one radian and returns
inside the lost interval. Both estimates exceed 400 mm peak error while
the previous reading remains eligible. The fixture demonstrates the
cost of holding old data during sudden movement. It cannot determine a
safe timeout for real radio links.

## Forecasting on additional subjects

The expanded corpus has 49 distinct clips, 66,225 recorded frames and
275,763 interpolated ticks, counting each clip once. From the same
pinned mirror, the development group adds `01_07`, `05_06`, `11_01`,
`74_03`, `77_19`, `77_33`, `83_01`, `83_02`, `83_05`, `83_06`, `49_08`
and `56_07`. The held-out subjects are `06_08`, `09_12`, `82_01`,
`85_02`, `90_01`, `91_01`, `104_01`, `115_01`, `118_01` and `125_01`.
The latter group was first scored after choosing the hybrid parameters.
It includes a ten-frame static clip (`82_01`), too short to encounter a
packet gap. Use these commands with all files in `target/cmu-validation`:

```powershell
.\dev.cmd test --release --locked --bin SlimePanda cmu:: -- --include-ignored --nocapture --test-threads=1
.\dev.cmd test --release --locked --bin SlimePanda gap_phase_sweep -- --ignored --nocapture
```

`cmu-check` adds three predictions to `six_board` and `six_board.stress`.
They use the same received board snapshots and score the same ticks
as the baseline. Each feeds the existing body constraints directly.
This assumes the fixture's perfect identity calibration. History resets
on missing or zero-confidence poses or intervals over 20 ms.

- **Linear** uses the last two distinct rotations, taking the shorter
  arc. Limits are 12 rad/s, 20 ms and 8° of advance.
- **Adaptive** smooths small changes and weights velocity by agreement
  with the previous derivative and speed. Advance is limited to 25 ms
  and 8°. This approach lagged on some slow sidesteps.
- **Hybrid** blends the usual motion filter with linear prediction. It
  accumulates evidence of consistent angular velocity over four updates.
  One agreeing update alone has no effect. A reversal restores smoothing;
  the blend also fades back to the usual filter between 10 and 20 ms of age.

### Ten held-out subjects

Hip-relative ankle / knee RMS in mm, pooled over both sides and all
eligible ticks. Long recordings contribute more than short ones.

| Input | Ticks | Baseline | Linear | Adaptive | Hybrid |
|---|---:|---:|---:|---:|---:|
| Clean | 51,760 | 6.80 / 3.83 | 4.72 / 2.69 | 5.82 / 3.37 | 5.33 / 3.04 |
| Combined faults | 48,558 | 29.85 / 5.17 | 28.94 / 4.41 | 29.04 / 4.45 | 29.36 / 4.59 |

Hybrid improved both clean metrics on every held-out clip. With faults,
ankle RMS increased on `104_01` (45.92 to 45.97), `115_01` (24.18 to
24.26) and `118_01` (26.69 to 26.79). Peak error on `90_01` increased
from 252.50 to 252.84 mm. `104_01` has two orientation discontinuities;
its left knee X channel jumps from 0° to 74.81° at frame 73. These frames
remain scored. Clean interpolation favors linear extrapolation because
inputs and references share a smooth source.

`gap_phase_sweep` adds 0, 400, 800, 1200 or 1600 ms to the packet gap
clock alone, keeping slip, noise, drift and the recorded motion fixed.
At each offset the hybrid reduced pooled ankle RMS by 0.48–0.54 mm and
knee RMS by 0.56–0.58 mm. Two or three clips per offset had higher ankle
RMS. This reuses the same ten clips; it is a sensitivity check.

### Independent noise and abrupt stops

`noise_and_stop_sweep` uses five seed and timing combinations for each
condition. Each scores 600 ticks. Inject independent uniform rotation
vector components per board, with the bounds below. A moving left thigh
rotates at 3 rad/s for 240 ms, stops for 240 ms and returns at the same
speed. Its shin moves oppositely at 40% of that speed. Both ankles count.

| Motion / component bound | Baseline ankle RMS | Linear | Adaptive | Hybrid |
|---|---:|---:|---:|---:|
| Still / ±0.15° | 0.51 | 2.67 | 0.80 | 0.51 |
| Still / ±0.6° | 3.03 | 10.69 | 4.60 | 3.03 |
| Stop / clean | 2.45 | 0.76 | 1.41 | 1.38 |
| Stop / ±0.15° | 2.75 | 2.68 | 1.83 | 2.17 |
| Stop / ±0.6° | 5.22 | 10.36 | 5.45 | 5.22 |
| Stop / ±1.5° | 16.90 | 25.86 | 17.21 | 16.90 |

Linear amplifies uncorrelated noise. Hybrid preserves most of the
baseline's stationary smoothing in this fixture. At ±1.5° it offers
no meaningful improvement. All forecasts remain offline; actual IMU
noise, clock offsets and sensor mounting are unmeasured.
