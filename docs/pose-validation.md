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
