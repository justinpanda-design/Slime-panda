# Slime Panda development record

## Scope and acceptance, 2026-12-23

Started from clean `main` at `9f9c8a5` (0.3.0), following `cb87d90` and `5aaeecc`. All 19 original release tests passed locally. Preserve history and the existing checkout. Use **SlimePanda** for the executable and future repository name; `slime-panda` is the Cargo package. Version 0.3.5 is an internal milestone. There is no configured remote or project distribution license.

Foundation gates: build the new executable; keep existing captures readable; test legacy state migration and rollback safeguards; exercise the same sensor failures in replay and live state; retain burst coalescing; check the browser demo and keyboard controls; pass workspace release tests, formatting and strict Clippy. Use [README](../README.md) commands. The server must start without a renderer. Physical validation has separate gates below.

## Review and priorities

1. **Immediate correctness.** Sequence holes cannot establish packet loss. On a gap over 50 ms preserve the 2 ms quiet wait and 6 ms maximum. Suppress velocity learning and extrapolation while publishing a suspected backlog. Resume after separately timed samples. A delayed packet arriving at normal cadence remains indistinguishable from fresh motion without firmware timestamps. Capture failures and battery state in [SVN2](validation.md); record queue drops separately. Ignore ping echoes in sequence reports. Replay samples all arrivals at a tick together, starting at first arrival. This models ideal deadlines; live scheduling can differ.
2. **Architecture.** The workspace extracts `panda-protocol` as a pure codec. The executable owns `server` (socket and workers), `tracking` (time-driven state), `motion` (calibration, filtering and prediction), `skeleton` and `body` (solve), `viewer` (optional local I/O), `recording` and `report`. Keep stable Rust, glam, Serde and dedicated threads. Profile allocation per snapshot and lock contention before considering Tokio or a matrix library. The viewer still couples anchor input and solve scheduling; separate the bridge consumer before adding a desktop process. Move JSON serialization off the publisher if measured tick misses justify it. Registry writes use a bounded queue sized for all 64 discoveries. Add graceful interruption, streaming replay, synchronized anchor/reset events and configuration snapshots. The 100 ms stale rule and five-sample neutral calibration can reject stationary sensors with suppressed updates.
3. **Product.** Phase 4 needs constrained segment rotations, validity, a mock driver and the [coordinate and conflict tests](steamvr.md). Require zero duplicate devices, stale tracker invalidation and restart recovery before live use. Phase 5: a separate desktop client needs local discovery, battery and connection diagnostics, explicit role confirmation, calibrated preview and accessible seated alternatives. Evaluate Tauri/WebView2 against a native shell on startup cost, packaging, keyboard access and server deadline misses. Reuse the [design tokens](design.md). Measure setup with new and returning users against 5 min and 30 s. Phase 6: opt-in overlay, playspace restoration and audio. No automatic movement or safety boundary edits.
4. **Experiments, phases 7–11.** Neutral `world × inverse(rest)` cancels a fixed mount under a shared heading. It cannot recover independent yaw drift. A hinge rejects lateral knee motion and the lowest-foot assumption fails in jumps and seated poses. Compare alignment with and without head turns, and contact hysteresis against free stepping, jumps, pivots and intentional sliding. Require lower drift or sliding without more false locks, resets or latency. Record failures by movement and participant. Preserve a deterministic CPU path.
5. **Hardware-dependent.** Historical [evidence](audit.md) describes six boards; no current sensor count, driver version or Wi-Fi behavior was verified. Follow the [physical baseline](validation.md). Log host scheduling, per-board gaps, queue drops and driver frame timing separately. Compare against the official server on matched motion with independent time-aligned references. Include median, p95, p99, maximum, missing samples, stationary jitter, per-joint error, recovery latency, CPU and memory. Repeat across users, placements, movement abilities and networks. Keep research captures local and consented.
6. **Long term.** Phases 12–14 require accessibility and installer testing, license review, rollback, 24-hour stability, real-world comparisons and only then broader platform and hybrid sensor work. Treat 500 Hz, sub-ms p99 processing and percentage improvement goals as targets. Report raw sampling rates separately.
7. **Explicit authorization.** Stop before changing installed VR software, drivers, persistent settings, firmware, Unity projects, external distribution, uploading private data, purchases, destructive work or licensing changes. No registration in integration tests.

## Measurements

Windows x64 release on this PC, December 23. `bench captures/clean.svr --runs 100`, one warmup, 36,000 synthetic datagrams, in-memory report only. Original executable median 4.3762 ms, p95 5.3835 ms; 0.3.5 median 4.1410 ms, p95 4.9911 ms, p99 5.7143 ms, maximum 6.2030 ms. Original used upper middle for even runs; new summaries use nearest rank. Single runs with uncontrolled background load cannot demonstrate a speedup.

`evaluate captures/stall.svr` board 1: 6,000 rotations, 20 coalesced, 5,980 published, zero holes on both builds. New `solve` yielded 3,563/3,600 frames as in Phase 3. `thirty_two_boards` at 100 Hz for 2.5 s: 8,000/8,000 received and selected, last interval 500.01 Hz, ingress p99 3 µs. This excludes rendering, solver, network travel, socket backlog and driver. The [server guide](server.md) defines timing boundaries. Demo: 690/720 frames solved, browser keyboard stepping verified. Physical accuracy, freeze resolution, WCAG conformance and endurance remain unverified.

## Research leads

- [Wear and Go, preprint](https://arxiv.org/abs/2611.22894): accumulate evidence for persistent assignments separately from motion inference. Six prescribed sites and stable mounts limit transfer. Compare a bounded movement-window assignment score against manual labels, including symmetric movements and abstention rate.
- [VAIC](https://siplab.org/projects/VAIC): video can provide an independent calibration reference. Its camera requirement and 13-sensor evaluation limit direct transfer. Keep video optional and local; compare repeatability against neutral calibration with identical placement.
- [GRIP, CVPR 2026](https://openaccess.thecvf.com/content/CVPR2026/html/Hori_Ground_Reaction_Inertial_Poser_Physics-based_Human_Motion_Capture_from_Sparse_CVPR_2026_paper.html): pressure insoles provide contact evidence unavailable from orientation alone. Use labeled contacts for evaluation before considering learned estimates. Never treat a low foot as measured ground reaction.

No model, dataset or upstream implementation has been imported. Recheck source, dataset and derived model terms before reuse. `dev.cmd metadata --locked --offline --format-version 1` found 30 third-party packages with declared licenses; review notices including Unicode-3.0 before distribution. MIT OR Apache-2.0 remains a candidate for original code pending owner approval.

## Phase 4 checkpoint: offline rotations

The [segment API](solver.md#segment-api-phase-4-offline-work) now exposes 13 constrained global and parent-local orientations per solved frame. Acceptance: normalized quaternions, parent composition within 1e-6 rad, reconstructed shin and IK limb endpoints within 1e-8 m in the fixtures, no segments on reset, and live loopback JSON with age and source labels. Debug and release each passed 33 tests, including the protocol crate. An intermediate release binary was blocked by Windows Application Control (4551). An independent debug run exposed a duplicate Clap argument group, fixed with a distinct viewer group and a CLI regression test. Final checks passed with security settings unchanged.

`solve captures/stall.svr target/phase4-stall.jsonl` retained 3,563/3,600 solved frames. Output grew from 4,814,337 to 12,648,242 bytes. Longest new line in this fixture: 3,724 bytes excluding newline. Budget for larger UDP receives on other motions; do not assume a 4 KiB buffer suffices. A single release invocation took 115.8 ms including startup, parsing, solving and output. No per-tick deadline claim follows. Next: implement the [offline mock protocol and space-transform fixtures](steamvr.md#validation-gates). Live registration still requires separate approval.

## Phase 4 checkpoint: simulated driver

Implemented `panda-bridge`, neutral space conversion and `bridge-check`. See [test methodology and measurements](steamvr.md#offline-check). The five wire fixtures match the local JAR. All 49 debug tests passed. The final release run passed 46 tests including all new bridge tests; Windows Application Control blocked the server integration executable before its three tests started (4551). Those three passed earlier during this milestone and in the final debug run. An earlier release run had blocked the empty bridge unit harness; the later bridge tests ran successfully. Formatting and strict release Clippy passed. No system policy changes.

Next: validate a bounded writer and expiry under backpressure with a private mock transport. Test late activation, abrupt EOF and stale status delivery. Validate real device selection and physical offsets separately. The session currently selects mock IDs only. The default six-role example lacks foot measurements and therefore produces waist-only bridge output; confirm actual sensor inventory before deciding whether to offer explicitly estimated feet. Do not register devices or edit runtime settings without approval.

## Phase 4 checkpoint: transport stress (runtime validation incomplete)

See [transport stress](steamvr.md#transport-stress-scenario) for the writer policy and fault schedule. On December 23, an intermediate Windows debug build with the new writer, before incremental input decoding, completed 100 deterministic repetitions of each scenario. Timings below cover both simulated sessions combined, with one reference run and one warmup. These are debug timings; do not compare directly with the earlier release benchmark.

| Scenario | Positions | Blocked ticks | Coalesced | Median ms | p95 ms | p99 ms | Worst ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Normal | 276 | 0 | 0 | 19.8825 | 20.6549 | 21.3137 | 21.5376 |
| Stress | 234 | 78 | 42 | 19.9345 | 20.5377 | 21.1658 | 21.9318 |

Stress observed 22 messages ignored before activation, a 10 ms simulated valid origin, 12 invalidations, one abrupt EOF and three orderly device disconnects. No hardware or OS pipe latency is measured. The final revision adds incremental decoding, a partial-message timeout and a 70 ms delayed controller tail. Compilation, formatting and strict release Clippy passed. Windows Application Control (4551) blocked both final executables and five test targets in each profile. Only the protocol test ran and passed in each final suite. No protections were changed. The intermediate numbers do not validate the final reader.

**Next gate:** run both workspace suites and `bridge-check` with and without `--stress --runs 100` in an approved build environment. Verify the split-input timestamp, starvation, partial write, timeout, disconnect and reconnect cases before moving to a private OS transport. No live driver registration.

## Phase 4 checkpoint: anonymous pipes and recovery

On December 23, 2026, the Windows release run passed 45 application tests and one protocol test. A targeted rerun confirmed all 14 application bridge tests passed. The [pipe fixture](steamvr.md#private-pipe-check) matched in-memory reports in both scenarios, including the delayed controller timestamp check. Separate regressions covered truncated pipe input, headset age at publication, blocked invalidations, retry fairness and negotiation reset.

Formatting and strict release Clippy passed. Application Control (4551) prevented the bridge library, wire, CLI and server test targets from starting in release. Debug also blocked the application tests; only the protocol test passed there. The standalone executables were blocked, so the CLI flags, codec short-write test and 100-run pipe timings remain unverified in this revision. No policy changes were made.

Next: complete those checks in an approved environment. Keep live registration gated on explicit approval and a plan for stale poses after activation or abrupt disconnection.

## Phase 4 checkpoint: six-board stance and release benchmarks

December 23, 2026, Windows x64. The [stance fixture](solver.md#six-board-stance-check) scored 1,000 ticks with 1.492 mm horizontal RMS, 3.050 mm peak horizontal, 2.344 mm peak height and 0.510° peak knee error. Left ankle eligibility was absent for 120 ms, including 10 ms after packets resumed. Waist and right ankle remained available. This is synthetic reconstruction with ideal mounting and dimensions. Physical drift, noise and contact remain unmeasured.

The release CLI completed 100 measured runs per command below, run separately. Times in milliseconds cover both sessions together (1,200 virtual ticks). Each command checked repeatability against its reference. Pipe timings include the synchronized worker and thread setup. They do not measure motion-to-photon latency.

| `bridge-check --runs 100` options | Median | p95 | p99 | Worst |
|---|---:|---:|---:|---:|
| Default | 2.1951 | 2.3389 | 2.4010 | 2.6761 |
| `--stress` | 2.1521 | 2.2788 | 2.4120 | 2.4283 |
| `--pipes` | 7.7923 | 9.5253 | 10.4586 | 11.5887 |
| `--pipes --stress` | 8.0023 | 9.4480 | 10.1546 | 10.1809 |

Both transports received 21,426 bytes and sent 9,964 bytes normally or 8,554 under stress. Stress retained 234 positions, 42 coalesced poses, 78 blocked ticks and 10 ms simulated origin exposure. Live registration remains gated.

Final workspace runs: 53 debug and 7 release tests passed. Application Control (4551) blocked bridge library, wire and server harnesses in both profiles, plus the release application unit harness. All six CLI tests passed in both profiles. Before tightening the stance test tolerances, all 15 bridge application tests passed separately in both profiles. The final release `stance-check` printed identical measurements. Formatting and strict release Clippy passed.

## Phase 4 checkpoint: alternating leg lifts

December 23, 2026, Windows x64 release `stance-check --stress`. Each [synthetic scenario](solver.md#alternating-leg-lifts) scored 10,000 ticks, five lifts per side. Values below are rounded to three decimals.

| Inputs | Planted horizontal RMS / peak (mm) | Lifted 3D RMS / peak (mm) | Peak moving knee error (°) |
|---|---:|---:|---:|
| Clean | 0.045 / 0.395 | 1.516 / 2.353 | 0.475 |
| Noise | 1.973 / 6.218 | 4.460 / 10.503 | 1.915 |
| Yaw drift | 2.561 / 4.901 | 5.598 / 13.355 | 0.619 |
| Both | 2.988 / 8.185 | 6.843 / 17.160 | 1.997 |

For the chosen amplitudes, drift alone produced more lifted ankle RMS error than noise alone, while noise produced more peak knee error. These results establish a baseline for comparing future filter changes. Hardware performance and the relative importance of these effects on physical trackers remain unknown.

Both profiles passed 55 tests each, including exact repeatability within each build and both CLI modes. Windows Application Control (4551) blocked the bridge library, wire and server test executables in each profile. Formatting and strict release Clippy passed.

## Adaptive motion filter

Compared the preceding `a79870b` fixture with the [updated filter](solver.md#geometry-and-configuration) on December 23. Release `stance-check --stress` results in mm:

| Inputs | Planted horizontal RMS / peak | Lifted 3D RMS / peak |
|---|---:|---:|
| Clean | 0.045 / 0.395 | 1.517 / 2.354 |
| Noise | 1.532 / 3.718 | 4.272 / 9.672 |
| Drift | 2.561 / 4.901 | 5.599 / 13.355 |
| Both | 2.714 / 6.811 | 6.752 / 16.534 |

Noise-only planted RMS fell 22% and peak fell 40%. Four additional disjoint synthetic noise sequences in debug gave 1.498–1.745 mm planted and 4.244–4.367 mm lifted RMS. Clean and drift-only lifted RMS increased by less than 0.001 mm. Independent yaw drift remains unresolved.

The stationary alternating ±0.01 rad test improved from 0.001289 to 0.000786 rad RMS. For a 90°/s yaw start, reversal and stop sampled by the solver at 500 Hz, angular RMS in degrees fell from 0.4054 to 0.3800 (50 Hz inputs), 0.2069 to 0.1889 (100 Hz), and 0.1534 to 0.1486 (200 Hz). Peak errors were 3.3386°, 1.5636° and 1.0995° respectively. These are deterministic synthetic errors. The tests do not establish headset latency or physical accuracy.

Formatting and strict release Clippy passed. Debug ran 50 passing tests; seven CLI tests failed launching the application under Windows Application Control (4551). Release ran eight passing tests including all CLI checks. The release application unit harness and both profiles' bridge library, wire and server harnesses were blocked.

## Contact estimate and stabilization preview

December 23, 2026. [Offline method](solver.md#contact-estimate-and-stabilization-preview). Each scenario has 10,000 scored support ticks and 7,410 ticks with the moving ankle raised at least 20 mm. No contact was detected on that moving ankle during those 7,410 ticks in any scenario.

| Inputs | Support detections | Highest lift with contact (mm) | Planted RMS before → preview (mm) | Lifted RMS before → preview (mm) |
|---|---:|---:|---:|---:|
| Clean | 9,888 | 7.79 | 0.045 → 0.090 | 1.517 → 1.550 |
| Noise | 9,914 | 11.27 | 1.532 → 1.240 | 4.272 → 4.284 |
| Drift | 9,892 | 7.98 | 2.561 → 2.556 | 5.599 → 5.603 |
| Both | 9,918 | 11.27 | 2.714 → 2.564 | 6.752 → 6.758 |

Keep corrections diagnostic-only: clean support and all lifted RMS scores worsened, and the four extra noise sequences included contact at up to 12.51 mm of lift. Tests also cover stale shin recovery, a 0.2 m/s slide, invalid points, time discontinuities and the correction bound. Both profiles ran 60 passing tests each, including all application and CLI tests. Windows Application Control (4551) blocked the bridge library, wire and server test executables in each profile. Formatting and strict release Clippy passed.

## Offline physical baseline tooling

The [baseline command](validation.md#six-board-baseline) processes existing captures. A 120-second `simulate` run supplied 72,000 synthetic packets. The release CLI found six continuous boards and zero recorder drops. All six stillness checks failed as expected for continuously moving sine inputs, and all six return angles were null. Tests also cover known orientation changes, quaternion sign flips, short recordings, cross-phase outages, brief faults, missing extensions, duplicate sequences, restarts and recorder drops.

Final debug and release runs passed 65 tests each. Windows Application Control (4551) blocked the bridge library, wire and server harnesses in both profiles. Formatting and strict release Clippy passed. No physical motion was recorded or analyzed.

## Adaptive stabilization experiments

The first backtracking-only trial still moved the clean ankle during touchdown (0.068 mm planted RMS versus 0.045 raw and 0.090 with the old preview). Adding settling time and vertical taper removed all corrections in the clean and drift-only lift runs. In the noise run, raw → original preview → adaptive planted RMS was 1.532 → 1.240 → 1.287 mm, and lifted RMS was 4.272 → 4.284 → 4.275 mm. With both disturbances, adaptive planted and lifted RMS were 2.588 and 6.752 mm. The four extra noise sequences also improved planted RMS by more than 8% with less than 0.01 mm increase in lifted RMS.

In the separate [floor motion checks](solver.md#adaptive-preview), the original preview added 0.862 mm RMS on a slow slide and 1.224 mm on a clean shuffle. The adaptive version added zero on both, zero on the low step, and under 0.003 mm peak on the toe pivot. Noisy shuffle RMS was 1.500 mm raw, 1.221 mm with the original preview and 1.217 mm adaptive. All are synthetic. The earlier preview remains available for comparison. Neither alters published poses.

59 tests passed per profile. Windows Application Control blocked bridge library, wire and server tests in both profiles and the release CLI harness. All eight debug CLI tests failed launching the application (4551). Formatting and strict release Clippy passed.

## Relative yaw comparison

December 23, 2026. [Isolated leg solver experiment](solver.md#relative-yaw-experiments), release build. Hip-relative ankle RMS (mm):

| Scenario | Current | Midpoint | Guarded midpoint | Preserve thigh |
|---|---:|---:|---:|---:|
| Opposite drift +5° / −3° | 4.425 | 0.869 | 0.907 | 4.345 |
| Opposite drift with noise | 5.576 | 3.513 | 3.573 | 5.513 |
| Thigh only +6° | 5.243 | 2.608 | 2.633 | 5.214 |
| Actual leg turn +6°, shin −6° | 0.407 | 2.608 | 2.599 | 0.005 |
| Shin only +6° | 0.407 | 2.608 | 2.599 | 0.005 |
| Common +5° | 4.345 | 4.345 | 4.345 | 4.345 |
| Axial twist up to 8° | 0.000 | 4.274 | 0.000 | 0.000 |
| Vertical shin, opposite drift | 13.796 | 2.760 | 13.796 | 13.796 |

The midpoint corrupted axial twist, so a second check compares the longitudinal shin direction with the hinge plane. This rejected all twist and vertical-shin samples. The latter gives up a potential improvement where independent evidence is missing. Preserving thigh heading addressed the shin-only regression but left most thigh drift. None of the alternatives identifies the source of disagreement reliably enough for automatic application. No live behavior changed.

Final workspace runs: 69 debug and 61 release tests passed. Windows Application Control (4551) blocked bridge library, wire and server harnesses in both profiles and the release CLI harness. The release executable separately completed `stance-check --stress`. Formatting and strict release Clippy passed.

## Neutral calibration under stalls and slow motion

The previous running mean could follow a 5° turn over 500 ms while each sample stayed within 2.5° of the updated mean. Comparing the beginning and end of the hold rejected that turn while still accepting alternating ±2° noise. The six-board regression held the sixth board's last sample at 490 ms and confirmed that calibration completed only on receiving its 520 ms update. A separate regression covers zero-confidence recovery and a subsequent successful hold. See [calibration rules](solver.md#neutral-calibration).

Final debug and release workspace runs passed 71 and 63 tests respectively. Windows Application Control (4551) blocked the bridge library, wire and server harnesses in both profiles, plus the release CLI harness and release benchmark. Formatting and strict release Clippy passed. A debug `bridge-check --pipes --stress --runs 100` retained 234 positions, 78 blocked ticks, 42 coalesced updates and 10 ms simulated origin exposure. Debug median 35.6467 ms and p99 40.1604 ms cover both sessions combined. No physical test was performed.

## Six-board reconstruction and fault recovery

The unanchored solver previously transferred pelvic pitch to unmeasured feet, letting toe height change the estimated floor. Regression tests cover seated and crouched poses at three headings, measured foot override and an inverted pelvis. The [offline reliability check](solver.md#offline-reliability-check) separately exercises headset-anchored motion. It also checks that a board reset or faulty sensor retires a pending rotation as expired.

An initial release run covered 86,400 virtual seconds in 108.059 seconds: 43,200,000 ticks, 8,640 board restarts and 25,920 waist invalidations. The p99 upper bound was 5 µs, maximum 1.4156 ms, zero ticks over 2 ms. Working set sampled near 5, 45 and 85 seconds was 5,730,304 / 5,697,536 / 5,697,536 bytes. These samples cannot rule out leaks. This run preceded the per-role issue display and included an unintended second duplicate per cycle because a sensor status consumed the next rotation's sequence number.

After correcting the generator, a release run of 360 cycles took 4.898 seconds for 1,800,000 ticks. It reported 360 duplicates, 360 late packets, 7,200 sequence holes, 7,200 coalesced rotations, 720 expired rotations and 1,080 invalidations. The p99 upper bound was 5 µs, maximum 0.7556 ms, zero ticks over 2 ms. Both runs peaked at 11.263 mm ankle error and 0.553° knee error. These figures apply to this synthetic schedule only.

In the isolated yaw comparison, the synthetic independent cue reduced common drift RMS from 4.345 to 0.375 mm and opposing drift from 4.425 to 0.296 mm. Losing 20 observations raised the latter to 1.727 mm with 180 fallback ticks. A fixed 4° reference bias introduced 6.069 mm RMS on clean data. Neutral alignment reduced it to 0.081 mm but left 3.990 mm when the bias appeared halfway through the trial. No reference correction is enabled in the solver.

Browser validation of a five-second synthetic replay with a 200 ms stall confirmed that issue navigation paused on stale and recovering frames, wrapped, and showed six ready inputs on the next frame after recovery. Final workspace runs passed 75 debug and 66 release tests. Windows Application Control blocked the bridge library, wire and server harnesses in both profiles and the release CLI harness. Formatting and strict release Clippy passed.

## Independent motion and randomized recovery

- [Pose validation](pose-validation.md): 54 synthetic cases and 11,541 public CMU frames across eight clips. The knee now uses the closest point on its permitted arc. Crawling remains a significant failure case. The alternative wider hinge and residual swing are offline.
- [Network validation](network-validation.md): nine schedules isolate latency, loss and simultaneous dropout. The 60 ms receipt-age preview trades availability for lower error and depends on a transit bound that has not been measured.
- [Yaw trials](yaw-validation.md): rejecting inconsistent reference changes helped with sudden reference movement but failed on gradual shifts and some genuine IMU errors. No automatic correction was enabled.
- [Bridge lifecycle tests](steamvr.md#offline-lifecycle-regressions): seven new cases. A final debug run of 100 stressed pipe exchanges retained 234 positions, 78 blocked ticks and 10 ms origin exposure per scenario. Real driver disconnect behavior remains unknown.
- [Motion Lab](motion-lab.md): browser checks on a 300-frame export confirmed 293 ready, six stale and one recovering frame per sensor. Grouped navigation reached frames 157 and 163. A pose pinned at frame 61 showed 0.0 mm at that frame and 192.5 mm displacement at frame 181, with measurement suspended while lost.

Server, solver replay and soak now reuse sensor pose buffers, with an identity-change regression checking that old samples are cleared. UDP JSON publication reuses its byte buffer. Three 600,000-tick release soak samples before reuse took 1,524 / 1,496 / 1,473 ms; intermediate builds with reuse took 1,441 / 1,448 / 1,419 ms. Both groups had p99 ≤4 µs. Other edits and concurrent tasks make this an indicative comparison only. The final debug one-hour soak ran concurrently with the network matrix, completed 1.8 million ticks in 39.541 seconds, p99 ≤39 µs, maximum 1.6134 ms and zero measured ticks above 2 ms.

Final workspace runs passed 93 debug and 83 release tests. The opt-in CMU corpus test passed separately in both profiles. Formatting and strict release Clippy passed. Windows Application Control (4551) blocked bridge library, wire and server targets in both workspace runs, the release CLI harness and final release application. Code Integrity event 3077 confirmed a signing policy rejection. No policy changes were made. Physical accuracy, real radio timing and live SteamVR integration remain unverified.

## Axis reversals, mounting and prediction

The [expanded motion corpus](pose-validation.md#axis-continuity-and-adaptive-flexion) isolates a paired rotation reversal in two clips from the same subject. The [mounting experiments](mount-validation.md) show that gradual shin rotation on a strap can match actual knee motion exactly. [Additional rotation prediction](network-validation.md#causal-rotation-lead-offline-only) increased peak error during a sharp delayed reversal. These comparisons are offline only.

Debug: 92 workspace tests passed plus three opt-in tests run separately (both CMU groups and the 60-cycle prediction comparison). All ten CLI tests failed launching the application due to Windows Application Control. Release: the protocol test passed; the application and CLI test harnesses were blocked. The bridge library, wire and server targets were blocked in both profiles. Formatting and strict release Clippy passed. No hardware, live VR software or security policy changes.

## Six-board replay and combined faults

[Motion replay](pose-validation.md#six-board-motion-replay) now covers 27 distinct clips with matched fault trials. Sharing knee extension improved ankle results on subject 141 at the cost of knee accuracy. [Repeated neutral holds](mount-validation.md#competing-diagnostic-confirmed-repeat-of-neutral) exposed inconsistencies but could not identify their cause. [Damping](network-validation.md#conservative-damping-offline-only) reduced clean sharp-turn error and slightly increased blackout peak error. All three experiments remain offline.

Workspace runs with `--include-ignored` passed 104 application tests and one protocol test in both profiles, plus ten debug CLI tests. Windows Application Control (4551) blocked the bridge library, wire and server targets in both profiles and the release CLI harness. Formatting and strict release Clippy passed.

## Held-out prediction and repeated calibration

The [49-clip corpus](pose-validation.md#forecasting-on-additional-subjects)
includes ten subjects reserved for testing the prediction parameters.
Hybrid prediction improved clean ankle and knee RMS on each of those
subjects. With combined faults, both pooled metrics improved across five
packet-gap timings, with individual regressions at every timing.
[Holding prediction confidence](network-validation.md#holding-prediction-confidence-through-a-gap-offline-only)
reduced outage peaks but increased some sharp-turn peaks.
[Peer comparisons](mount-validation.md#seeded-returns-hip-versus-peer-median)
identified single-board shifts in ideal returns but frequently flagged
unchanged mounts under larger posture and drift errors. These results
support further offline evaluation. The live solver remains unchanged.

Workspace runs with `--include-ignored` passed 113 application tests and
one protocol test in both profiles, plus ten debug CLI tests. Windows
Application Control (4551) blocked the bridge library, wire and server
test executables in both profiles and the release CLI harness. Formatting,
strict release Clippy and staged whitespace checks passed.

## Incremental replay and validation priorities

Starting at `2f105c9`, the recording loader collected every packet before
the first analysis step. The [streaming reader](validation.md#streaming-replay)
preserves file validation and replaces that storage in six commands.
Only the explicit in-memory benchmark still needs the complete packet list.
The [wire fixture](validation.md#wire-through-reconstruction) now checks
the production replay clock using both bundle formats. A separate regression
prevents the last pre-handshake gap from triggering a false backlog report
on a new connection.

Debug and release workspace runs with `--include-ignored` each passed
117 application tests, 12 CLI tests and one protocol test. After extending
the compact fixture to compare both bundle formats, the two pipeline tests
passed again in debug and the release workspace repeated the same counts.
Application Control (4551) blocked the bridge library, wire and server
targets in both profiles. Strict release Clippy and formatting passed.

## Synchronized sessions and runtime diagnostics

[SVN3](sessions.md) now covers staggered synthetic board arrivals, timed
head and controller observations, calibration resets and mock publication.
The fixture checks driver eligibility for both six and eight boards. The
live recorder still uses SVN2. Exact replay percentiles continue to use
per-interval storage.

The [profile and shutdown tests](server.md#shutdown-and-optional-tick-profiling)
cover tick accounting, worker failures, queue draining and flush errors.
[Motion Lab](motion-lab.md) shows per-role confidence and recovery.
The [desktop design](design.md#desktop-architecture-proposed) describes
the boundary between a future shell and the server. The [turn experiment](network-validation.md#blackout-across-a-direction-change)
found three peak regressions in five gap timings; keep prediction unchanged.

The extended release workspace run passed 130 application, 13 CLI, three
wire, three server and one protocol test. Windows Application Control
blocked the bridge library test executable (4551). Formatting, strict
release Clippy and the release build passed.

## Desktop replay and independent motion checks

The [Windows client](desktop.md) now reads a versioned synthetic snapshot
stream. [BROAD validation](imu-validation.md) separates measured gyro
forecasts from production prediction on decimated optical poses. Raw
extrapolation won on clean RMS; the production predictor won on all three
21 ms trials at ±1.5° injected noise per axis. The new blend remains
experimental. [Outage tests](network-validation.md#what-can-be-known-during-a-reversal)
now include partial loss, stationary suppression, opposite continuations
and the cost of earlier expiry. [Recorder stress](server.md#combined-recording-and-motion-lab-stress-tests)
preserved solver updates under a saturated capture queue.

With `--include-ignored`, debug passed 140 application, 13 CLI and one
protocol test. Release passed those plus three server and three wire
tests. Application Control blocked the bridge library in both profiles
and the debug server and wire targets. After adding noise sensitivity,
the focused debug BROAD test and full release suite passed the same
executed checks. Five Python tests, formatting and strict release Clippy
passed. See the desktop page for the separate DLL execution block.

Remaining work:

1. **Replay completeness.** Define explicit consent and retention controls
   before adding any physical capture of anchors or dimensions.
2. **Pipeline coverage.** Transfer the simulated suppression and partial
   outage schedules to synchronized SVN3 sessions. Keep storm recovery and
   sharp reversals as promotion gates for prediction changes.
3. **Runtime isolation.** Profile the publisher with synthetic recording,
   viewer and slow-consumer workloads before moving serialization or
   changing threading. Test graceful interruption, disk failures and
   bounded shutdown independently of sensor accuracy.
4. **Operator feedback.** Surface evidence of missing input, stale anchors,
   low prediction confidence and recorder drops separately in Motion Lab.
   Keep inferred feet, unresolved heading and mount ambiguity visible.
   Driver activation and crash invalidation remain live integration blockers.
