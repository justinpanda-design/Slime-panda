# Changelog

## 0.3.5 — local development

- Added a Windows desktop replay client and versioned Rust snapshot stream. Retain solver, input and anchor transitions between 60 Hz samples.
- Tested partial outages, direction changes hidden by packet loss, stationary suppression and concurrent recorder saturation. Compared gyro and optical motion on three public BROAD trials. The new prediction alternatives remain offline.

- Replayed the soak and network fault schedules (partial and staggered loss, stationary heartbeats, delay, duplication, reversals, hand loss, resets, silence after EOF) as synthetic SVN3 sessions and matched board, eligibility and mock-wire results against the old paths; the only divergence is a 4-message soak writer stall.
- Added synthetic SVN3 sessions with timed anchors, calibration resets, embedded settings and mock driver checks. Motion Lab shows per-role freshness, suppression and recovery.
- Added Windows console shutdown and optional `serve --profile` timing. Compared a shared-silence prediction strategy offline and retained the existing production predictor after reversal regressions.

- Stream completed SVN1/SVN2 captures through analysis, playback and solving. Validate the recording before playback or export. Keep backlog diagnostics within a single connection and exercise the production replay loop from synthetic wire packets through joint reconstruction.

- Extended offline replay to 49 motion clips, compared linear and adaptive prediction under noise and five packet-gap timings, and tested confidence during outages and peer comparisons across 2,160 neutral returns.

- Added six-board replay across 27 motion clips, combined sensor and packet faults, and offline comparisons for knee extension, repeated neutral holds and prediction damping.

- Slime Panda executable, workspace protocol library and themed Motion Lab with keyboard replay.
- Version 1 device registry with automatic legacy backup. SVN2 capture includes sensor state, battery and an end marker with recording drops. SVN1 remains readable.
- Suppress prediction on backlog, handle ping echoes and align replay tick boundaries. Add p99 and worst report timings and 32-board loopback coverage.
- Solved JSON frames include segment orientations, their sources and input ages. Increase receive buffers for the larger frames.
- Added `bridge-check` for isolated protocol-2 sessions, coordinate conversion, anchor expiry, reconnects and synthetic output checks.
- Added `stance-check` to measure six-board ankle and knee reconstruction during a synthetic squat and verify one-sided shin dropout recovery.
- Added `stance-check --stress` to compare planted and lifted ankle errors under repeatable rotation noise and yaw drift.
- Adjusted orientation smoothing to reduce jitter while retaining response during direction changes. Added 50/100/200 Hz reversal tests and four additional synthetic noise sequences.
- Added offline contact estimates and a bounded horizontal stabilization preview to `stance-check --stress`. Preview corrections stay out of live and replay poses.
- Compared adaptive stabilization against the original preview during slides, shuffles, pivots and low steps.
- Added offline yaw comparisons for independent sensor bias, common drift, axial twist and intentional leg turns.
- Required fresh observations across all assigned sensors for neutral calibration and added a slow-turn check using the start and end of the hold.
- Kept inferred feet level under pelvic tilt and preserved measured foot rotations.
- Added `soak-check`, counted pending rotations lost to sensor faults and reconnects, and exposed per-role issues and sample ages in Motion Lab.
- Tested independent synthetic thigh heading cues with outages, neutral offsets and shifts after calibration.
- Added seeded network simulations, public CMU knee comparisons and asymmetric pose tests. Corrected knee projection near the angle wrap.
- Reused sensor snapshot and publication buffers, strengthened offline bridge invalidation and added fault markers, sensor history and pinned poses in Motion Lab.
- Expanded offline comparisons to 18 motion clips, paired axis reversals, sustained knee flexion, sensor displacement and prediction during sudden changes of direction.
- Added `baseline` for offline six-board coverage, phase timing, stillness and return-angle checks on two-minute recordings.
- Added `bridge-check --stress` for output backpressure, delayed activation, split input and abrupt disconnection. `--pipes` runs either scenario over private anonymous OS pipes.
- Preserved the original headset observation time through publication, cleared session state on negotiation timeout, and kept blocked invalidations pending while sharing retry capacity with motion.

## Earlier prototype

- `9f9c8a5` — 0.3.0 skeletal solver, motion filtering and Motion Lab.
- `cb87d90` — persistent tracker server and loopback tests.
- `5aaeecc` — compatibility research, recording and replay.
