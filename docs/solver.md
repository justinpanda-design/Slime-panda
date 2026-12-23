# Phase 3 · Motion Lab

`SlimePanda` computes skeletal positions in Rust. The browser displays the resulting frames. An offline HTML export is self-contained and works without a running server. It embeds motion data; keep personal recordings and exports private.

## First live session

1. Close the official server. Use the standalone `serve` command on a trusted private LAN, outside a VR session. Identify which physical tracker corresponds to each `board:sensor` pair by powering boards on one at a time. See [server setup](server.md). Stop the server before saving assignments.
2. Use `assign` to label each sensor, or copy `examples/six-roles.json` to `state/roles.json` and edit the mapping to match the actual boards. The example is hypothetical. Providing `--roles` replaces registry labels for that run. Map only active sensors. Do not assign a single ankle sensor to both shin and foot.
3. Start the viewer, then open `http://127.0.0.1:8787/`. The live page is served only on loopback. Use the numeric address as written. Omit `--roles` if using saved assignments.

```powershell
$app = ".\target\release\SlimePanda.exe"
& $app serve --viewer 8787 --roles state/roles.json --seconds 120 --capture captures/body-01.svr
```

4. Face forward, stand upright with feet parallel and arms at your sides. Hold for at least half a second, until all assigned trackers have supplied fresh samples. `Waiting for sensors` indicates an absent, stale or recovering input; inspect the terminal sensor rows. A new board handshake restarts neutral calibration for the mapped skeleton. If the pose is misaligned, return to neutral and restart, or send the reset message below.
5. Check one leg at a time, then slow knee bends and turns. Watch the active input count and knee angles. A partial pose estimates missing segments from parent orientations. `Signal lost` suppresses the entire skeleton when all inputs are stale. The visualizer centers the camera on the pelvis.
6. After the timed run, reopen official SlimeVR for normal use. To inspect the recording, run one of:

```powershell
& $app solve captures/body-01.svr captures/body-01.html --roles state/roles.json
& $app solve captures/body-01.svr captures/body-01.jsonl --roles state/roles.json
```

The replay solver samples the Phase 2 state at virtual 500 Hz and exports at approximately 60 Hz. HTML supports up to 180 seconds and JSON lines up to one hour. New filenames are required. Live sensor status, external anchors and reset messages are absent from SVN1 recordings. Use `--skeleton` to capture actual solved frames in an external consumer if needed. Synthetic sine recordings use the six example roles by default. Live captures use `--roles` or the saved registry. Recorder-only IDs are session-local.

## Neutral calibration

Progress follows the oldest of the latest assigned sensor observations. Each sensor needs at least five distinct samples, including two or more from 400 ms onward and one at or after 500 ms. Repeated solver ticks cannot finish the hold by themselves. Missing or zero-confidence observations, a backwards timestamp or a gap of at least 100 ms restart the hold. Repeated gaps over 50 ms can keep an input in recovery and prevent calibration.

Two checks detect movement. A sample over 3° from the updated running mean restarts the hold. The solver also compares the mean through 100 ms with the mean from 400 ms onward. If these differ by over 3° at completion, the solver requests a new hold. This catches gradual turns that stay near the running mean. These checks apply during calibration; after calibration a temporary signal loss can still yield a partial skeleton.

## Geometry and configuration

- Supported roles: `hip`, `chest`, `head`, and `left_` / `right_` followed by `thigh`, `shin`, `foot`, `upper_arm`, `forearm`. `waist`, `pelvis`, `hips`, side-specific `upper_leg`, `lower_leg` and `ankle` aliases are accepted. `ankle` means shin. Omit untracked roles.
- `--dimensions examples/dimensions.json` shows the generic defaults. Override any subset in a separate file, in metres. `hips` and `shoulders` are joint-to-joint widths. `spine` is pelvis to collar, `neck` collar to head center, `ankle` floor to ankle, and `foot` forward toe reach. Body lengths are fixed per run. No official configuration is imported or changed.
- Coordinates are right-handed, +Y up and −Z forward. Live rotations receive the server's −90° X-axis conversion. Calibration estimates a rest orientation per sensor. Subsequent relative rotations are `world * inverse(rest)`. Neutral alignment assumes consistent world headings. Independent sensor yaw errors still require physical validation.
- Quaternion filtering matches signs and estimates directional consistency from the ratio of averaged velocity magnitude to average speed. The velocity time constant varies from 14 ms for consistent motion to 25 ms for inconsistent motion. The orientation cutoff starts at 2–3 Hz and rises with directed speed. During reversals, a discrepancy above about 0.63° can raise it even when opposing velocities cancel. The cutoff is capped at 65 Hz. Prediction scales with freshness, limited to a 20 ms horizon and 8° advance. A gap beyond 50 ms resets angular velocity on the next update. Phase 2 freshness limits remain in effect. Prediction does not reconstruct missing observations.
- Fixed-length chains yield 18 points. The solver constrains torso and head rotation, projects knees onto a hinge with 0–155° flexion, and estimates arm positions from tracked segments or a relaxed posture. The lowest foot defines the floor when no head anchor is present. This approximation cannot measure horizontal travel, airborne height, absolute yaw drift or foot contact. The model does not implement foot locking, automatic long-term drift correction or SteamVR output.

## Six-board stance check

`SlimePanda stance-check` runs locally with six synthetic sensors (hip, chest, both thighs and both shins) and a synthetic headset. The reference motion assumes an upright torso, 44 cm thighs and shins, and fixed ankles 26 cm apart at 8 cm height. From 600 to 2,600 ms, thigh and shin pitches reach +45° and −25° along a squared sine curve. The reference headset moves backward and down to keep both ankles planted. Inputs arrive at 100 Hz; the solver runs at 500 Hz.

The check scores both ankles on every squat tick. Horizontal error is distance in the XZ plane from the known planted point. Height and knee errors are absolute differences from the reference. The regression limits are 2 mm horizontal RMS, 4 mm peak horizontal, 3 mm peak vertical and 0.7° peak knee error. They apply only to this noiseless fixture. No foot locking or filter changes are applied.

After the squat, the left shin skips packets from 2,800 through 2,990 ms. Its final observation at 2,790 ms expires at 2,890 ms. The first returning packet at 3,000 ms has zero confidence; the next timed sample restores eligibility at 3,010 ms. The check requires uninterrupted right ankle and waist eligibility. It evaluates estimated ankle positions internally. The bridge requires a separate foot measurement for foot tracker publication.

### Alternating leg lifts

`SlimePanda stance-check --stress` runs the same motion four times with fresh calibration: clean, noise only, drift only and combined. Each run starts upright for 600 ms and bends both knees to 30° over one second. The next 20 seconds contain ten alternating lifts starting on the left. A two-second squared sine pulse adds 40° forward thigh pitch and 15° backward shin pitch to the moving leg. Hip height stays fixed during scoring. The ideal headset follows the reference torso. This fixture isolates leg reconstruction; it omits balance shifts and headset noise.

The noise runs use matching deterministic rotation vectors with each local component sampled uniformly within ±0.35° at 100 Hz, including calibration. Drift ramps linearly about world Y during scoring toward +2°, −1°, +5°, −5°, −3°, +3° for hip, chest, left thigh, right thigh, left shin and right shin respectively. These are synthetic stress inputs chosen for comparison. No ICM-45686 measurements informed their magnitudes.

Each run scores 10,000 ticks against the clean reference. Planted ankle error measures horizontal displacement from its fixed point. Lifted ankle error measures 3D distance from the moving reference, including height. Both report RMS and peak in millimetres. Knee error is the largest absolute flexion error in degrees on the moving side. The reference advances at 500 Hz even between sensor updates, so filtering and prediction affect the clean score too.

### Contact estimate and stabilization preview

`stance-check --stress` also estimates stationary contact independently per ankle. It uses the estimated joint and the fixture's known 80 mm ankle height. It has no access to the reference motion or the identity of the supporting leg. Entry requires 80 ms within 6 mm vertically and 6 mm horizontally of a fixed starting point. Contact ends beyond 12 mm vertically or 10 mm horizontally, on missing or invalid input, or if time goes backward, repeats or jumps over 20 ms. A slow floor-level slide can still resemble a planted foot.

`support_contact_ticks` counts detections on the designated supporting side. `raised_contact_ticks` counts detections on the moving side when the reference lift is at least 20 mm (`raised_ticks`). `max_lift_while_contact_mm` includes the ambiguous interval near the floor. These are simulated labels; actual pressure, toe pivots and floor height are unknown on hardware.

The two `preview_` RMS values score a possible correction over the same ticks as their uncorrected counterparts. During estimated contact the preview moves the ankle horizontally toward a 40 ms exponential average, capped at 2 mm. The weight fades linearly to zero at 6 mm of vertical discrepancy. The preview never feeds back into detection or changes solved joints, exported poses or driver messages.

### Adaptive preview

`stance-check --stress` also reports `adaptive_` errors. The alternative estimates horizontal backtracking by subtracting the distance to the moving average from the exponentially decayed distance traveled (40 ms time constant). A straight slide produces zero excess. The correction weight rises linearly from zero at 0.8 mm excess to full at 1.8 mm. It ramps in over 100–200 ms from the start of a contact candidate and fades out at 2 mm vertical deviation from the moving average. The original height gate and 2 mm horizontal cap still apply. Both variants use fixed storage per ankle and only score hypothetical output.

`floor_motion` feeds ankle points directly into the detector at 500 Hz. Each case settles for 500 ms and scores four seconds: a 25 mm/s slide, a 4 mm amplitude 2 Hz shuffle, a 1 Hz toe pivot of ±0.15 rad at 180 mm radius, a 9 mm high step with 35 mm horizontal travel, and the shuffle with 1.5 mm sinusoidal disturbances at 8 and 13 Hz. These isolate detection from IMU reconstruction. They cannot establish real toe contact.

### Relative yaw experiments

`stance-check --stress` includes a `relative_yaw` comparison. This isolates the constrained leg solver: each trial feeds 1,000 synthetic orientations directly to `body::solve`, bypassing calibration, filtering and transport. The reference hip turns from 150° to 240° through five knee bends. Each metric measures 3D ankle displacement error relative to the hip in millimetres. The reference uses two 44 cm links. Bias ramps from zero to the named endpoint. The noisy case uses a separate sequence of bounded local rotation errors.

The current solver projects the shin onto the thigh's sagittal plane. `midpoint_rms_mm` instead first splits the signed horizontal angle between the two measured hinge axes equally. `guarded_rms_mm` only splits when the projected axes are usable, disagreement is 1–12°, and removing that disagreement reduces the shin's out-of-plane component by at least 65%. The check also requires sensitivity to yaw and a measurable initial discrepancy. `preserve_thigh_rms_mm` uses the same checks but rotates only the shin. `accepted` counts samples where the checks permit correction. No state is carried between samples.

The `thigh_only` and `turned_leg` cases deliberately yield the same measured orientations. One has 6° of thigh drift; the other has 6° of actual leg rotation and −6° of shin drift. Relative heading alone cannot distinguish these. A common bias is also invisible to a comparison between the two sensors. Keep these methods offline until an independent reference can resolve the ambiguity and temporal behavior is validated.

An additional experiment assumes a separate world-space thigh hinge observation every ten ticks with up to 0.4° of sinusoidal error. The six boards and headset alone do not provide this measurement. `referenced_rms_mm` applies a quarter of each new discrepancy change to a running thigh correction, rejecting discrepancies above 12° and discarding the correction after 30 ticks without an update. `aligned_reference_rms_mm` first subtracts the mean signed offset from ten paired neutral observations before drift starts. A reference that moves relative to the thigh after calibration can still cause errors. Both methods remain offline.

### Offline reliability check

`soak-check --cycles N` repeats a ten-second virtual schedule 1–8,640 times (default six). A single solver and mock bridge session span the run. Six 100 Hz inputs drive 500 Hz solves for sitting, deep crouching and a step that alternates sides each cycle. Independent link geometry supplies the headset and expected ankle positions. Errors include the intervals between arrivals. The hold and recovery checks exercise a shin backlog, hip and headset outages, duplicate and late packets, blocked writes, sensor failure and board restart. The mock peer retains a stale waist for 30 ms while invalidation is blocked. Only the waist can be registered in this configuration.

The check verifies eligibility every tick, decodes bridge messages, checks the final disconnect and accounts for accepted rotations. Timing uses a fixed histogram: `tick_p99_upper_us` is the first whole microsecond covering 99% of iterations, or null above 2 ms. `ticks_over_2ms` counts measured overruns. The clock runs as fast as possible without UDP, physical sensors or a VR runtime. Timing includes synthetic input and checks; it cannot establish real-time scheduling or end-to-end latency.

## Optional loopback data channels

```powershell
& $app serve --viewer 8787 --skeleton 6971 --anchors 6972 --roles state/roles.json
```

`--skeleton` sends one UTF-8 JSON datagram per tick to `127.0.0.1:6971`. It works with or without the browser. Fields: `us` (monotonic host time), `status`, `progress`, `inputs` (role to freshness confidence), `joints` (name to XYZ metres), `knee_deg` (left, right), `anchored`, `hand_ik`. Empty joints indicate no valid body solution. Consumers must expire old data if the stream stops. `--publish` remains the separate raw per-board channel.

`--anchors` accepts local UDP messages in the same coordinate frame. Each message replaces the last one. All fields are optional; refresh targets at least every 100 ms. A head target translates the skeleton so its head matches that point. Each hand target uses analytic two-link inverse kinematics with reach and elbow limits. The upper-arm sensor, if available, guides elbow direction. Example:

```json
{"head":[0,1.68,0],"left_hand":[-0.32,1.25,-0.35],"right_hand":[0.32,1.25,-0.35]}
```

Send `{"reset":true}` once while standing neutral to re-zero. No headset or controller driver is connected automatically. The receiver is local and unauthenticated. Stop the server when finished.

## Segment API (Phase 4 offline work)

JSON frames also carry `input_age_us` by fresh sensor role and `segments` by the 13 supported roles. Age is elapsed host time since packet receipt. `segments` is empty while calibrating or lost. Each solved entry has `parent` (null for hip), `world_xyzw` in the calibrated solver frame, `local_xyzw` relative to the parent, and `source`. These are active rotations: `world = parent_world × local`. The root uses identity for its parent. Quaternion signs are equivalent. Parent chains: hip → chest → head; hip → thigh → shin → foot; chest → upper arm → forearm.

`sensor` indicates that the corresponding input contributed to the constrained solution. A shin uses the solved hinge, so its twist is discarded. `inferred` indicates missing direct input. An inferred foot follows pelvic heading with a level sole, preventing pelvic pitch from driving the toe below the floor. Actual toe lift remains unknown. `ik` indicates a hand position target; the solver swings the prior orientation onto the solved arm direction. Axial twist remains ambiguous, especially near opposite directions. Use freshness and all contributing roles when deciding validity. Neither the `source` label nor a solved pose alone authorizes VR output.

`input_issues` appears only when an assigned role has a problem: `missing_board`, `missing_sensor`, `offline`, `waiting`, `sensor_error`, `stale` or `recovering`. A recovering input can have a raw rotation with zero confidence. Motion Lab shows age and confidence for ready inputs. **Next input issue** pauses at the next exported frame where a problem starts or changes and wraps to the first such frame. Multiple changes in one frame count once. Brief transitions between exported frames may be missed.

## Verification

The release tests cover quaternion sign equivalence, nontrivial mounting, calibration with alternating ±2° readings, turn rejection, bounded prediction, stale data and reconnect, squat geometry, unreachable IK targets, UDP target expiry, the HTTP frame response and recording replay.

- Alternating ±0.01 rad stationary yaw at 100 Hz: predicted RMS 0.001289 rad over 400 post-warmup samples. This is one synthetic noise pattern. It does not establish physical jitter reduction.
- Ideal 45° thigh and −45° shin: 90° knee flexion, expected pelvis height and grounded toes. A constant-velocity test verifies that bounded lead reduces error at the next 10 ms sample.
- Six-board 60 s playback: 3,570 of 3,600 output frames solved for both clean and 5% loss plus 2° noise. The first 30 frames are calibration. A 200 ms stall produced 3,563 solved frames, with stale poses suppressed. Counts indicate availability, not accuracy.
- Motion Lab demo: 12 simulated rotations at 100 Hz over 12 seconds, with marching and a squat. 690 of 720 exported frames have joint positions. No personal motion data is used.

Physical tracker validation, real-world calibration quality, end-to-end latency and comparison with official skeletal results remain outstanding.
