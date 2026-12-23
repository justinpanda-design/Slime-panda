# Slime Panda — engineering handoff to Codex

**Checkpoint: 23 December 2026 · internal 0.3.5 · Windows x64 · offline development**

| Item | State at handoff |
|---|---|
| Working project | Existing `SlimeVR-Next` checkout, branch `main`, clean before handoff documentation. Preserve the directory and history. |
| Last implementation commit | `cad2f45439ec46d68e36c769205cd7ca1bc3dc70` (28 commits through this revision). Handoff documentation follows it. |
| Identity | Slime Panda; `slime-panda` Cargo package, `SlimePanda.exe` engine, `SlimePanda.Desktop.exe` optional Windows replay client. |
| Distribution | No configured remote, release tag, public release or approved distribution license. All commits local. |
| Ready today | Rust tracking and solving prototype, offline replay, synthetic and public-data validation, browser Motion Lab, mock driver protocol. Desktop builds, but Windows blocked the last rebuilt DLL. |
| Still gated | Physical testing, personal capture, real tracker inventory, live driver integration, VRChat, real-world superiority and release readiness. |

**Navigation:** [Pasteable prompt](CODEX_START.md) · [Transfer, build and exact checks](docs/codex-runbook.md) · [Development record](docs/foundation.md) · [CLI guide](README.md) · [Changes](CHANGELOG.md) · [Privacy](SECURITY.md) · [Contribution rules](CONTRIBUTING.md).

This document summarizes the owner's goals and the state of the software.
The linked technical documents contain detailed methods, tables and earlier
failures. They span multiple revisions. When an older “next step” conflicts
with newer evidence, check the code, revision and measurements first.

## 1. Owner's goals and working agreement

Build an independent, high-performance Rust full-body tracking and VR control
platform with existing SlimeVR hardware compatibility. Aim for practical gains
in precision, responsiveness, stability, diagnosability, accessibility and
ease of setup. Preserve deterministic CPU replay, bounded resources, privacy
and a maintainable server that works without a UI. The owner wants the
strongest practical software foundation before any physical test. If an
approach fails, investigate why, test alternatives and keep useful evidence.
An improved mean alone is insufficient grounds for deploying a change.

Permitted development so far: local implementation and commits, reading
public research and suitably licensed data, synthetic and virtual-time
workloads, isolated loopback tests, private anonymous pipes, independent
validation, profiling and documentation. Parallel work is useful with
disjoint file ownership. Coordinate Rust builds: simultaneous tests and
relinking the same Windows executable can cause access-denied/LNK1104.

**Do not infer further authorization.** No connections to physical trackers,
LAN discovery, personal recordings, opening the real device registry, live
SteamVR or VRChat, real named driver pipe, installing/registering devices,
changing installed VR software, Unity, firmware, drivers, playspace or safety
boundaries, security exceptions, purchases, destructive changes, licensing
changes, pushes, private uploads or publication. Ask separately before any
such step. A new checkout or another agent does not relax the boundary.
Never bypass Application Control. Existing live command examples describe
possible future procedures. They are outside this task.

## 2. Hardware and compatibility contract

- Historical December 13 evidence identified **six official SlimeVR v1.2
  boards**, ESP8266/ESP-12E target, primary ICM-45686, sensor 0, firmware
  0.7.4, protocol 23. Official server v21.1.0 was the reference. Configured
  feet do not prove eight measured sensors. Current firmware, assignments,
  extension sensors, network, installed driver revision and physical timing
  are unknown. Preserve stock firmware and settings. See [audit](docs/audit.md)
  for exact source revisions and attribution limits.
- Typical simulated roles: hip, chest, left/right thigh, left/right shin.
  See [example roles](examples/six-roles.json) and [dimensions](examples/dimensions.json).
  Two extra measured foot orientations enable separate foot candidates.
  Six-role geometry estimates ankle locations and level soles with pelvic
  heading. It **must not publish inferred feet as measured trackers**.
- Big-endian UDP outer type and sequence. Full bundle 100 and compact
  bundle 101 have different size/ID widths. Firmware 0.7.4 declares full
  bundles; compact decoding is additional server compatibility. Type 17
  normal rotations use XYZW. Ordinary frames lack raw gyro history and
  sensor sample timestamps. Host arrival age does not measure transit time.
  Quiet updates can be intentional. Forward sequence holes are not a direct
  packet-loss percentage. Separate late, duplicate, dropped, stale and
  coalesced events. No real freeze cause has been established.
- Keep `%LOCALAPPDATA%\SlimeVR-Next\devices.json` private. Without
  `LOCALAPPDATA`, the fallback is `state/SlimeVR-Next`. Board ordinals
  depend on array order. Version 1 supports 64 boards, strict validation,
  exclusive locking, synced temporary writes and a byte-preserving migration
  backup. **Opening legacy state can migrate it even when just reading
  roles.** Use fresh synthetic state, never the owner's files. See
  [registry migration and rollback](docs/registry.md).

## 3. Architecture and invariants

| Area | Implementation and commitments |
|---|---|
| Workspace and CLI | `Cargo.toml`, `Cargo.lock`, `dev.cmd`, `src/main.rs`. Rust 2024, stable MSVC, Clap, Serde, glam, anyhow. Keep the lockfile. The server has no Java, desktop or SteamVR runtime dependency. |
| Protocol | `crates/panda-protocol/src/lib.rs` pure wire decode, normalized packets and metadata; identity separate from recordings. `tools/Reference.java` is a historical optional Java comparison. |
| Server | `src/server.rs`, `src/server/`, `src/registry.rs`. Dedicated receiver, tick loop, dashboard, registry and recording workers. Bounded queues: 2,048 capture packets, one dashboard snapshot, up to 64 discovery saves. Full recorder counts losses without blocking pose updates. Worker failure is reported. Windows `serve` handles Ctrl+C/Break by flag, drain and join; `record` is separate. `--profile` measures deadline delay, skipped ticks and work. |
| Tracking state | `src/tracking.rs`. Target 2 ms/500 Hz publisher, skip missed deadlines. Sensor state is latest-value. Handshake starts a new epoch. Reject duplicate and late non-handshake packets before they change liveness or health. One-second board liveness, 100 ms sensor expiry, recovery after gaps over 50 ms with 2 ms quiet wait capped at 6 ms. Zero confidence can carry raw data while prediction is suppressed. |
| Filtering and calibration | `src/motion.rs`, `src/skeleton.rs`. Normalize quaternions, handle equivalent signs, align fixed mounts, require observed stillness on all assigned sensors: 500 ms, at least five samples and two near the end, separated-window checks, 3° limits. Reset on reconnect or explicit reset. Adaptive angular smoothing, directional consistency and bounded prediction with 4 ms presentation lead, 20 ms time cap and 8° advance cap. Keep age, epoch and confidence barriers. |
| Body | `src/body.rs`, `src/body/pose_validation.rs`, `src/space.rs`. Right-handed metres, Y up, facing −Z. Device conversion includes −90° around X; synthetic data can use solver axes. 18 joints, 13 world/parent-local orientations, source labels, knee angles, optional head anchor and two-link hand IK. Knee projection uses the nearest point of the permitted 0–155° arc. Partial poses may use parent estimates; lost/calibrating frames must not reuse old geometry. [Solver guide](docs/solver.md). |
| Recording | `src/recording.rs`, `src/recording/pipeline.rs`, `src/report.rs`, `src/baseline.rs`. Incremental SVN1/SVN2, terminal drop counts, exact nearest-rank statistics and full input validation. `evaluate` uses board freshness rules; `replay` gives packet statistics. `compare` uses matched board assignments. `baseline` scores five phases over 120 s. [Format and validation](docs/validation.md). |
| Synchronized sessions | `src/bridge/timeline.rs`, `src/bridge/timeline/{fixture,tests,snapshots}.rs`. SVN3 synthetic: embedded roles, dimensions, axes, algorithm and tick rate; ordered packet, anchor, loss, reset and clock events. Arrival and observation time are separate for anchors. Reset clears poses and calibration while retaining board sequence and health. Complete replay validates output through an in-memory peer. [Session schema](docs/sessions.md). |
| Driver | `crates/panda-bridge/`, `src/bridge.rs`, `src/bridge/{transport,pipes,lifecycle}.rs`, `tools/BridgeReference.java`. Independently implemented protocol-2 subset using Prost 0.14.6; five Java-reference wire fixtures. In-memory and private anonymous-pipe checks only. See [driver protocol, coordinate contract and hazards](docs/steamvr.md). |
| Simulation | `src/bridge/stance.rs`, `stance/{contact,yaw}.rs`, `src/bridge/soak.rs`, `soak/network.rs` and `network/{lead,damping,hold,silence}.rs`. Virtual clocks, independent reference geometry, seeded fault profiles, delays, loss, duplication, reversals and eligibility checks. Truth and source clocks stay outside estimators. |
| Motion research | `src/cmu.rs`, `src/cmu/` including `replay/forecast.rs`; `src/skeleton/mount.rs` and `mount/repeat/`; `tools/imu_validate.py`, `tools/imu_test.py`, `src/motion/broad.rs`. Separate retargeting, calibration and optical/gyro experiments. None requires physical tracker access. |
| Browser Motion Lab | `src/viewer.rs`, `src/viewer.html`. Self-contained offline HTML, optional local HTTP view in server mode, keyboard controls, themes, reduced motion, pinning, diagnostics and recovery history. Viewer currently also handles anchor I/O and solve scheduling. [Interaction guide](docs/motion-lab.md) and [design](docs/design.md). |
| Windows desktop | `desktop/SlimePanda.Desktop.csproj`, `MainWindow.xaml[.cs]`, `Replay.cs`, `SkeletonView.cs`, `NuGet.Config`. WPF .NET 10 client starts only its private Rust `desktop-replay` child. Per-load stdout snapshots, no network service, three camera views, timing controls, issue jumps, confidence, IK and mock totals. [Build and test](docs/desktop.md). |
| Test entry points | Inline unit tests, `tests/cli.rs`, `tests/server.rs`, `crates/panda-bridge/tests/wire.rs`, optional data tests, desktop `--self-test` and Python unit tests. The server tests use synthetic loopback. Keep user state isolated. |

### File semantics that must survive changes

1. SVN1 is legacy. SVN2 records normalized packet data and selected health
   metadata, with final `END N` for recorder queue drops. Truncation is
   rejected. It cannot establish upstream loss or detect arbitrary edits.
   Limits: 512 MiB, four million packets, line length below 1 MiB, boards
   1–64, nondecreasing times. Solver export: one hour, HTML: 180 seconds.
2. `play` and `solve` preflight the whole recording and rewind the same
   handle. Windows readers deny concurrent write/delete. Preserve equal-time
   file order, one-packet lookahead, 2 ms ticks, two drain ticks, 60 Hz
   export, exclusive output creation and one drop warning. Second-pass I/O
   can still interrupt output. `bench` deliberately loads all packets.
   Exact gap percentiles still retain intervals. End backlog pairing at a
   handshake. Always validate past the baseline scoring window.
3. SVN3 is a separate **synthetic-only** workflow. No physical SVN3
   recorder exists. The session clock starts at zero; events at a tick
   precede solving. Delayed anchors expire by observation time. Reject
   future or regressing observations and pre-loss/pre-reset observations.
   An explicit clock drives silent expiry. Normal HTML/JSONL exports can
   miss brief issues. Desktop schema `slime-panda/desktop/1` adds status,
   issue, anchor and IK transitions and the final tick to 60 Hz sampling;
   cap at 12,000 frames and 180 s. Do not treat frame spacing as uniform.

### Bridge safety is a release blocker

- Require negotiated, announced, selected, fresh OK/FULL observations.
  HMD role 19, index 0; controller roles 11 and 12. XYZ can be present
  on unusable IMU-only fallback. Keep the original HMD observation time,
  latest solve identity and per-role freshness through every write retry.
  Separate solver, driver and playspace transforms. Freeze calibrated
  heading; defer near-vertical initial head alignment.
- Publish only eligible current poses, never drain a pose backlog. Gate
  registration, maintain stable identities, invalidate first, rotate fair
  retries, repeat BUSY every 20 ms, use 100 ms freshness/stall limits and
  one-second negotiation timeout. Clear state on reset/EOF. Orderly close
  sends DISCONNECTED. A newer observation cannot rescue an older solve.
- The simulated activation race exposed a valid origin for **10 ms**;
  a blocked invalidation left a stale waist visible for **30 ms** in a
  separate fixture. There is no reliable activation acknowledgement.
  Abrupt EOF can strand the prior peer's last pose. Registration may
  persist settings. Real named pipes, actual driver build, offsets, OVR
  coexistence, shutdown and crash recovery remain unverified. Any future
  live trial needs explicit permission and an independent fail-safe plan.

## 4. Complete implementation history

Chronological, one row per existing implementation/documentation commit
before this handoff. Use `git show <id>` to inspect decisions and tests.

| Revision | Accomplishment |
|---|---|
| `5aaeecc` | Compatibility audit, Rust UDP capture, replay and diagnostic benchmarks. |
| `cb87d90` | Tracker server, persistent identity, freshness and loopback validation. |
| `9f9c8a5` | Calibrated solver, prediction, live and replay Motion Lab. Original 19 release tests preserved. |
| `d32345b` | Slime Panda workspace and branding, protocol extraction, versioned registry, SVN2 sensor health and stall handling. |
| `c2b44db` | Constrained local/world segment orientations, age and IK provenance. |
| `c463e8e` | Offline driver protocol 2, transforms, anchors, validity and reconnects. |
| `9ebd551` | Bounded writer, delayed activation and backpressure. |
| `f2685ee` | Private anonymous pipes, incremental decode and stale recovery. |
| `b52a60c` | Six-board planted ankle reference and isolated shin recovery. |
| `a79870b` | Controlled noise and yaw drift comparison. |
| `99b9999` | Adaptive consistency smoothing and reversal controls. |
| `e638fa2` | Contact scoring and bounded stabilization preview. |
| `7018220` | Phase coverage, guarded return angles and baseline diagnostics. |
| `9a34b40` | Adaptive stabilization against intentional floor movements. |
| `ad84444` | Relative yaw, shin twist and ambiguous leg-turn controls. |
| `e04a5ef` | Per-sensor observed neutral stillness requirement. |
| `ca6bccc` | Level inferred feet, issue diagnostics, endurance and heading tests. |
| `73e8797` | Public CMU knee validation, lossy networks, snapshot reuse and bridge lifecycle hardening. |
| `bb22dfb` | Paired axis flips, deep flexion, mount faults and causal forecasting. |
| `dbe1812` | Six-board combined faults, balanced knee, repeated neutral and reversal strategies. |
| `6f9bf8a` | Expanded held-out motion, packet-gap phases, confidence holding and seeded returns. |
| `2f105c9` | Debug validation record; historical 124 debug and 114 release passes. |
| `75ff846` | Streaming SVN1/2, reconnect diagnostics, both bundle formats through production solve; 130 passes per profile. |
| `6b981cb` | Synchronized SVN3, six/eight-board fixtures, calibration resets, mock publication and export. |
| `05b7503` | Graceful Windows server stop, profiling, shared silence experiments, Motion Lab recovery diagnostics. |
| `4141474` | Hidden turns, partial/staggered outages, stationary suppression, strict availability and recorder saturation. |
| `3eb3d87` | Pinned BROAD data, gyro vs optical evaluation, Rust prediction and noise comparisons. |
| `cad2f45` | Standalone Windows replay client and versioned Rust snapshots. |

## 5. Evidence and decisions

The measurements below are from different checkpoints and environments.
Use linked methods to reproduce them. The previous implementation cycle's
test counts and fresh handoff smoke checks are in the [runbook](docs/codex-runbook.md).

### Production engineering

- Historical loopback: 32 boards at 100 Hz for 2.5 s, 8,000/8,000 selected,
  last reporting interval 500.01 Hz, ingress p99 3 µs. Excludes transport
  travel, backlog, tick wait, full solve and rendering. An earlier Java
  parser benchmark did less work than the Rust benchmark. No complete
  server speed or accuracy ranking follows. [Server evidence](docs/server.md).
- [Streaming replay](docs/validation.md): 338,826 synthetic packets,
  sampled peak working set in decimal MB: evaluate 102.80 → 5.62–5.63,
  replay 103.11 → 9.18–9.49, baseline 102.87 → 5.66–5.67. One before,
  three after per command. Nine reports matched byte for byte. A separate
  five-second stalled solve retained 266/300 solved frames and identical
  JSONL. Full and compact wire fixtures each decoded 896 bundles and
  produced identical frames for 753 solver ticks.
- [SVN3 regression](docs/sessions.md): both examples span 1,426 ticks.
  Six boards: 1,591 packets, 849 anchored ticks, calibrations at 516 and
  2,316 ms, positions `[140,0,0]`, invalidations `[4,0,0]`. Eight boards:
  2,133 packets, 847 anchored, 518 and 2,318 ms, positions `[140,132,135]`,
  invalidations `[4,5,5]`. Order is hip, left foot, right foot. All
  registrations had matching orderly disconnects. Retain exact tests.
- [Runtime](docs/server.md): synthetic profiling cost 44.9 ns/tick release,
  116.3 ns/tick debug in separate 5,000-tick batches. Concurrent in-memory
  recorder: 1,800/1,800 recorded in 3 virtual seconds. Forced stalled
  recorder: 6,000 selected, 2,048 recorded and 3,952 explicitly dropped
  in 10 virtual seconds. Ordered drain, accurate footer and write failure
  tested. The combined test serializes frames; it does not draw them.
  Blocking disk/dashboard output can still delay shutdown indefinitely.
- Historical soak: 24 virtual hours/43.2 million ticks on an earlier
  generator with an extra duplicate per cycle. After correction one
  virtual hour/1.8 million ticks completed, p99 upper bound 5 µs and
  zero observed ticks over 2 ms. Earlier network matrix: 48 aggregate
  virtual hours across nine profiles; at combined 30% loss, 90.00%
  availability, 13.83 mm RMS, 142.23 mm peak, 186 ms worst recovery.
  Do not claim wall-clock endurance or transfer those timings to current code.
- [Desktop](docs/desktop.md): 197/198/197 snapshots drawn across three
  example loads. Offscreen median 1.197–1.300 ms, p95 2.021–2.239 ms.
  Playback, transition navigation, reset and three views exercised. Latest
  formatted assembly was blocked on repeat launch. Browser Motion Lab
  remains independent. Neither UI has completed accessibility certification.

### Accuracy and research ledger

| Evidence | What worked, what failed, and decision |
|---|---|
| [Analytic fixtures](docs/solver.md) | Six-board squat: 1.492 mm horizontal RMS, 3.050 mm peak, 0.510° peak knee error. Left ankle unavailable 120 ms including 10 ms recovery. Ideal geometry only. |
| [Adaptive filtering](docs/foundation.md) | Stationary alternating disturbance RMS 0.001289 → 0.000786 rad; noisy planted ankle RMS 1.973 → 1.532 mm, peak 6.218 → 3.718 mm. Small clean/drift lifted regressions disclosed. Current baseline includes this filter. |
| Contact and stabilization | Early preview improved noisy planted RMS to 1.240 mm but harmed clean support and lifted errors. Adaptive taper gave 1.287 mm and protected clean slide/shuffle in its fixture. Contact can be false on low lifts. Keep diagnostic-only. |
| [Yaw](docs/yaw-validation.md) | Independent reference cues can improve synthetic common drift. A gradual biased reference can pass gates and worsen a true turn. Head and six body IMUs do not supply the hypothetical independent thigh cue. No automatic yaw correction. |
| [Mounts](docs/mount-validation.md) | 2,160 seeded neutral pairs. Peer median reduced missed 6° non-hip shifts 30/200 → 16/200 at ±2° drift/posture; 192/240 unchanged trials falsely flagged at ±5°/±4°. No automatic remap or diagnosis. |
| [CMU](docs/pose-validation.md) | 49 distinct clips, 66,225 recorded frames, 275,763 interpolated ticks. Retargeted hip-relative geometry uses 44 cm links. Ten held-out subjects: hybrid ankle/knee RMS 6.80/3.83 → 5.33/3.04 mm clean and 29.85/5.17 → 29.36/4.59 mm combined. Individual regressions at all five gap offsets. Linear amplification under noise; continuity can leave 547.57 mm peaks; balanced extension can trade ankle error for worse knees. Keep variants offline. |
| [Network](docs/network-validation.md) | Frozen weight reduced blackout peak 105.06 → 80.98 mm but sharp combined turn peak rose 102.75 → 116.04 mm. Shared silence recovered baseline turn peaks when the blackout was elsewhere. With the gap across the turn it regressed at 3/5 timings. Retrace cut the 5,800 ms peak 89.20 → 58.82 mm but raised the 5,740 ms peak 73.46 → 98.69 mm. Delayed arrivals exposed another +10.51 mm regression. Stopping also failed to dominate. No production promotion. |
| Missing information | Opposite motions with identical history place synthetic ankles 182.96 mm apart; at least 91.48 mm worst-case point error for that pair. A separate hidden knee bend exceeded 400 mm. Stricter 60 ms age selection can remove an entire turn. Report unavailable scores as null. A 50 ms simulated stationary heartbeat retained 600/600 window ankles; 150 ms retained 180/600 without losing a transmitted packet. Do not extend stale validity on speculation. |
| [BROAD](docs/imu-validation.md) | Three public trials, separate measured gyro and optical references. 21 ms hold → initial-rate forecast RMS: slow 1.9839° → 0.4634°, fast 8.4779° → 1.0399°, mixed 4.8374° → 1.5768°. Long integration without corrections: 17.19–41.71° RMS. This is a sensor-level baseline using optical initialization. |
| Rust optical replay | Decimated optical input and optical target share an instrument. Production Motion beat hold RMS at 10.5/21/42 ms on all three trials. Raw extrapolation won all nine clean RMS comparisons. With ±1.5° synthetic per-axis noise Motion beat raw on all three 21 ms trials. Experimental blend improved 6/9 noise rows, regressed in three; 3,555 errors >1° worse than Motion in noisy trial 21. Keep test-only. |

## 6. Suggested continuation, in order

These are proposed tasks for the next implementation request. They do not
grant authorization to cross the boundaries above.

1. **Reproducibility and a single offline report.** Re-run the runbook;
   record revision, versions, fixture hashes, command, seed, eligible/total
   counts, distributions, skipped inputs and blocked targets as JSON.
   Detect missing CMU/BROAD fixtures explicitly. Preserve a fast data-free
   path. Track Windows signing/execution as a separate owner/administrator
   decision. Keep outputs under ignored `target/`.
2. **Synchronized fault equivalence.** Move the partial/staggered loss,
   stationary heartbeat, delayed arrival and reversal schedules into SVN3
   synthetic sessions. Keep true sample time in the simulator. Match raw
   board outcomes, issue transitions, eligibility, reset and mock wire
   results, including equal timestamps, hand loss and silence after EOF.
3. **Uncertainty and stationary behavior.** Compare no-change, confidence
   decay, bounded hold and explicit abstention without silently overriding
   hard expiry. Include a stationary tracker and a disconnected tracker
   producing identical inputs, abrupt motion hidden entirely by silence,
   deliberate slide, seated posture, pivots, turns and state changes.
   Report both matched error and lost availability. Preserve earlier seeds.
4. **Broaden independent evaluation.** Verify licenses and pinned hashes
   before adding public trials. Keep untouched subjects and timing phases.
   Compare noisy optical forecasts with actual measured gyro baselines
   separately. Assess calibration, mounting and yaw observability. Require
   per-motion, tail and recovery evidence before changing live behavior.
5. **Practical desktop and runtime work.** Investigate approved build and
   signing options with the owner. Verify the final WPF build where allowed.
   Test keyboard/screen-reader use, DPI, long loads, cancellation, invalid
   files and slow display/disk. Improve setup diagnostics and accessible
   calibration previews with synthetic data. Keep presentation separate
   from server operation. Real configuration requires explicit confirmation
   and a validated server-side command boundary.
6. **Bridge safety before live use.** Model activation loss, driver-owned
   expiry, missing acknowledgements and abrupt process death independently.
   Prove safe invalidation in the mock; a client cannot guarantee what a
   disconnected real driver will do. Keep live integration gated.
7. **Only after new owner approval:** plan minimal, consented physical
   validation of inventory, timestamp limitations, stationary suppression,
   RF behavior, placement, calibration, independent synchronized references
   and matched official-server baselines. Physical tests, driver changes,
   publication and licensing are separate decisions. Longer-term overlay,
   playspace, audio, installer and hybrid-sensor work remain future scope.

**Completion standard:** document hypotheses and failures, retain a working
baseline and useful alternatives, test bounded resource use, exact replay
and rollback, provide executed counts and honest caveats, then make small
local commits. No current evidence establishes physical accuracy, absolute
heading recovery, end-to-end VR latency or superiority to the official server.
