# SteamVR bridge and OVR interoperability

**Design review, 2026-12-23.** Target Windows x64 and the existing [SlimeVR OpenVR driver v6.0.0](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/releases/tag/v6.0.0). The local driver tree in the [audit](audit.md) matches that tag. The historical protocol-2 log does not identify the installed build. No live connection, installation, registration or compatibility test was performed for this review.

Use an opt-in replacement for the **server side** of the driver's pipe. Keep the driver responsible for SteamVR device registration, pose submission and room conversion. Run only one tracker endpoint and pipe owner. Leave the official server, driver files, SteamVR settings and chaperone files untouched during development. **Even a test `TrackerAdded` can persist settings:** [TrackerDevice::Activate](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/TrackerDevice.cpp#L182-L206) writes a role under `/devices/slimevr/<serial>`; the source warns that it takes a SteamVR restart to apply. Gate registration separately from listening.

## Offline check

`SlimePanda bridge-check` exercises the protocol with an in-memory peer. `crates/panda-bridge` handles framed protobuf messages; `src/bridge.rs` handles input selection, session state and output validity. `src/space.rs` maps anchors and segment poses. The simulation runs the existing freshness logic and solver with eight neutral synthetic sensors, zero mounting offsets and selected mock controller serials. It does not connect to any installed driver. Six sensors in the example arrangement have no direct foot inputs: a separate regression test requires waist-only publication in that case.

Each session has 600 virtual ticks at 2 ms intervals. Device adds and OK statuses precede the version announcement at 20 ms. Missing version times out after one second; mismatch fails the session. Calibration completes at 520 ms. The HMD turns at 600 ms. Left controller samples pause from 600 to 750 ms, leaving only the right IK target after the 100 ms expiry. At 800 ms the HMD switches to rotation-only until 900 ms. A transport pause from 1,000 to 1,120 ms expires the last HMD observation at 1,090 ms. Independently timed expiry sends BUSY even without a new input batch. A fresh position restores validity. Closing sends DISCONNECTED and discards cached state. Neutral headings are +90° then −90°.

Acceptance: zero adds before a valid solution, one add per role per session, stable serials, no valid output while the HMD is invalid, hand-specific expiry, and neutral output within 0.1 mm and 0.01° of the expected geometry after wire conversion. The check exits with an error on invalid state or geometry. Tests additionally verify byte splits, short writes, EOF, malformed lengths, unknown events, anonymous OS pipes, ID overlap, incomplete XYZ, invalid quaternions and stale solver frames. The anonymous pipe test covers byte transport only. The diagnostic has no asynchronous writer, named pipe, real activation or chaperone access. Blocking I/O must remain on a separate worker in a live implementation.

**Windows x64 release, December 23, 2026.** `bridge-check --runs 100` reported 6 adds, 276 positions, 12 invalidations and 6 disconnects per two-session scenario. Maximum position discrepancy was 1.283 × 10⁻⁷ m rounded up; orientation discrepancy was zero in this fixture. One reference and one warmup preceded 100 identical measured runs. Nearest-rank median 2.523 ms, p95 2.7513 ms, p99 3.1836 ms, maximum 4.1318 ms for all 1,200 virtual ticks together. Includes generation, serialization, decoding, solving and peer checks. These timings exclude real transport, waiting and rendering. The geometry discrepancy measures synthetic conversion consistency only. There is no prior equivalent bridge benchmark.

### Transport stress scenario

`bridge-check --stress` uses the same two virtual sessions. The writer receives `WouldBlock` from 520–550 and 580–628 ms (end exclusive) in each. During the second interval the HMD and hands translate along X, changing each 10 ms. At 628 ms the peer expects only the latest translation from 620 ms. The first session ends with EOF without a disconnect message. The next session must negotiate, calibrate and register again. A simulated right controller frame starting at 990 ms is completed at 1,060 ms, without advancing the original sample time or causing a new HMD batch.

The first peer drops right foot updates until activation at 810 ms, including the first BUSY at 800 ms. It then starts at a valid origin, matching the [activation hazard](#activation-and-identity-hazards). With a 20 ms retry interval, the next BUSY arrives at 820 ms, yielding **10 ms of simulated origin exposure**. The phase of activation, blocked writes and runtime scheduling can increase this interval. A severed connection cannot deliver any retry. SteamVR-side invalidation after a process crash remains unverified and blocks live rollout.

`src/bridge/transport.rs` stores one dirty bit per role, recomputing from the current solve at each tick. It sends invalidations first, resumes at the refused role and commits a registration only after the entire frame is accepted. No historical poses are queued. A nonblocking sink is required. A short write terminates the session to avoid mixing two messages. Continuous write refusal reaches a 100 ms deadline. A complete frame accepted by an OS buffer cannot be recalled. The incremental decoder stores at most one 1,024-byte frame across reads. It timestamps its first byte and rejects incomplete frames after 100 ms even during silence. Input chunks are limited to 4 KiB. A zero-length read, malformed message, incompatible version or fatal write discards session state. Shutdown notifications are best effort.

`positions` counts decoded position messages including those ignored before activation. `coalesced_poses` counts replacements of pending updates; `blocked_ticks` counts polls refused by the output sink. `busy_retries` counts BUSY messages received while already invalid. No activation acknowledgement is available. These are diagnostic counters for the mock.

### Private pipe check

`bridge-check --pipes` creates two anonymous OS pipes per session. A worker runs the solver while the mock driver steps through the same schedule as the in-memory check. Each direction has a 4 KiB limit per tick. A synchronous channel conveys byte counts separately so silent ticks still advance virtual time. The worker reads each batch and feeds it to the decoder in seven-byte chunks. `input_bytes` and `output_bytes` count protocol bytes from the solver's perspective, including orderly shutdown messages. The pipe and in-memory reports must agree on every field except `pipes`.

The fixture uses blocking reads and writes. `--stress` injects write refusals before the pipe transfer. EOF comes from closing a real pipe handle. Timing includes thread creation, synchronization and teardown. This fixture cannot establish named-pipe compatibility, real driver activation behavior or a production latency bound.

Publication checks the age of the headset observation used in the solve even when a newer observation has arrived. A refused initial BUSY remains pending until accepted or replaced by fresh motion. Initial invalidations have priority; subsequent retries rotate with motion. Negotiation timeout discards cached identities and samples.

### Mock fault matrix (bridge safety)

`bridge-check --stress` and `--pipes --stress` add a `safety` object to the report. The baseline fields (234 positions, 78 blocked ticks, 42 coalesced, 12 invalidations, 22 ignored, 10 ms exposure) are unchanged and a test pins them; plain `bridge-check` has no `safety` field. The matrix is computed once per process from `src/bridge/safety.rs`, which injects each fault alone into the production `Writer` and reads the result from a separate mock driver (`src/bridge/safety/driver.rs`). The mock driver decodes the real wire bytes and models only visibility: whether a valid pose is shown, and whether it is only the default origin pose. It is not the real driver.

**Exposure** is the time a valid pose is visible while the client wants none (stale), or while only the default origin pose has been shown. Counting matches the baseline fixture: one sample per 2 ms tick, taken after the client write and driver events of that tick, so every figure carries a quantisation of up to one tick. Each row is the worst case over fault phases at tick resolution. `null` in the JSON (unbounded below) means still exposed at the end of a 1.5 s window. Mitigations are `Policy` values on the writer. `Policy::default()` is the shipped behaviour and changes no wire bytes. All mitigations use only existing Added, Position and Status frames, so the five Java-reference fixtures still apply. The driver rows marked *proposal* need a driver change and are not wire changes.

| Fault | Baseline | Best client-side result | Notes |
|---|---:|---:|---|
| Activation loss while the client is invalid (fixture phase, activation 810 ms) | 10 ms | 2 ms | BUSY every tick instead of every 20 ms. Worst phase is 20 ms to 2 ms. Cost: 7,124 to 16,574 bytes per run. The floor is one tick: nothing acknowledges activation. |
| Activation loss while the client is valid (origin shown until next pose) | 10 ms | 2 ms | Repeat the current pose every tick (heartbeat). Cost: 11,954 to 58,994 bytes per run. |
| Activation between registration and first pose (pipe takes `Added`, then refuses 40 ms) | 40 ms | 40 ms | Sending BUSY before the first pose did not help: the stalled pipe refuses the BUSY too. |
| Blocked invalidation, 30 ms (soak fixture) | 30 ms | 30 ms | Equal to the blockage. Nothing the client writes can pass a full pipe. |
| Blocked invalidation, 300 ms | unbounded if the driver holds on EOF; 100 ms if it clears on EOF | 20 ms only if the driver clears on EOF | A 20 ms stall deadline closes the pipe sooner. A driver that holds its last pose after EOF then stays exposed. |
| Missing acknowledgement (frames accepted by the pipe, dropped by the driver until 830 ms) | 40 ms | 30 ms | BUSY every tick. The client cannot tell a dropped frame from a delivered one, so only repetition helps. Exposure cannot go below the loss interval. |
| Driver-owned expiry (proposal) | none in protocol 2 | not a client matter | A 8 ms TTL flickers a valid tracker invalid for 260 ms per run with poses every 10 ms, and 0 ms with poses every tick. Heartbeat is a prerequisite for any TTL. |
| Abrupt client death | unbounded if the driver holds the last pose | 8 ms with a sidecar watchdog (death between frames), unbounded for death mid-frame | See below. |
| Abrupt driver death, pipe closed | 2 ms for the client to notice | 2 ms | The reader sees EOF on the tick it occurs. The client clears state and renegotiates. |
| Driver hung, pipe open | client notices after 580 ms | 116 ms | The client notices after the pipe buffer (assumed 4,096 bytes) fills plus the stall deadline. A 20 ms deadline with a pose every tick shortens it. The hung driver's pose is not affected. |

Other measured client death rows: with a driver TTL of 50 ms and poses per batch, 48 ms; with a TTL of 10 ms and poses every tick, 8 ms. A restarted client that adopts and invalidates every known role ends exposure after the restart time (500 ms in the row), so the interval before restart is not bounded by the client. Death with a driver that clears on EOF shows 0 ms at tick resolution, an assumption this repository has not verified.

**Hypotheses tested.**
- *Invalidate before activate.* Failed in the mock. Without an acknowledgement the client cannot order BUSY before activation, and a stalled pipe refuses the BUSY too. It remains harmless but costs a frame per recovery.
- *Faster BUSY repeat.* Works for activation loss and dropped frames, bounded below by one tick and by the loss interval. About 2.3 times the bytes.
- *Pose heartbeat.* Works for origin exposure while valid and is required for a TTL. About 4.9 times the bytes.
- *Shorter stall deadline.* Only fail-closed if the driver clears on EOF. If it holds, closing the pipe makes a blocked invalidation unbounded. Do not adopt it without evidence of the real driver's EOF behaviour.
- *Driver-owned TTL and invalid-on-activate.* Bound abrupt client death at the TTL and remove origin exposure. They need driver changes and are a separate proposal.
- *Sidecar watchdog* (a second process that holds a duplicate of the pipe handle, hears a heartbeat from the main process and sends BUSY when it stops). Bounded at 8 ms when the main process dies between frames. If it dies mid-frame the driver's decoder swallows or rejects the BUSY frames and exposure stays unbounded: protocol 2 has no resynchronisation marker. A killed process tree, power loss or a kernel crash removes the sidecar too. Not implemented outside the mock.

**What the client cannot fix.**
1. A disconnected, hung or dead real driver. The client can clear its own state and stop publishing. It cannot change what the driver shows. Real EOF handling, pipe buffer size and activation timing are unverified.
2. Activation loss below one tick, because protocol 2 has no activation acknowledgement.
3. A blocked pipe: any frame, including an invalidation, waits for the driver to read.
4. Abrupt death of the whole client process tree with a driver that holds its last pose on EOF. Only a driver-owned expiry or invalid-on-EOF behaviour bounds this.

These results come from a model with assumptions stated above. No driver, SteamVR, named pipe or tracker was involved.

### Offline lifecycle regressions

Run `.\dev.cmd test --offline --locked --bin SlimePanda bridge::lifecycle` for the in-memory fault simulations in `src/bridge/lifecycle.rs`. The tests use virtual time and decode the output frames. They do not contact SteamVR.

- The version must finish **before** one second from the first read or solver tick, whichever occurs first. A partial frame times out at 100 ms, including when only the writer is polled.
- Only the latest solve in a session can provide motion. A new HMD observation or loss of HMD status invalidates that solve even at the same timestamp. At exactly 100 ms of sensor age, a blocked retry must invalidate the affected foot for a stale leg or foot input, and all three outputs for a stale hip or chest.
- EOF mid-frame, corrupt lengths or payloads, oversized reads and incompatible versions are injected with registered devices and a pending write. The replacement peer must negotiate, complete neutral calibration and receive one registration per role at the new origin and heading. These checks cover local teardown; the previous peer may still hold its last valid pose after an abrupt disconnect.
- Near-vertical head orientation defers initial alignment until a horizontal heading is available. Once calibrated, looking straight up preserves that heading. The mock applies its ±100 m per-axis input limit to each transformed tracker too. A foot beyond the limit receives BUSY independently of the other roles. This limit checks coordinate sanity only.

### Independent wire fixtures

`tools/BridgeReference.java` generates five framed examples using the generated classes of the [same JAR as the parser comparison](server.md#offline-reference-benchmark). Only generated message classes are used. The Java runtime emitted a deprecation warning for protobuf's `sun.misc.Unsafe` use. With `$jdk` and `$jar` from that guide:

```powershell
& "$jdk\bin\javac.exe" -proc:none -classpath $jar -d target tools/BridgeReference.java
& "$(Split-Path $jar)\jre\bin\java.exe" -classpath "target;$jar" BridgeReference
.\dev.cmd test --release --locked -p panda-bridge
```

Compare the printed hex lines to `crates/panda-bridge/tests/wire.rs`. Rust checks both directions, including explicit zero coordinates. The wire subset omits velocity, battery, user actions, and status extras. Prost 0.14.6 and prost-derive declare Apache-2.0, bytes declares MIT, and the added either, itertools and syn versions declare MIT OR Apache-2.0. No upstream schema or generated source is bundled.

## Windows protocol 2

References: [server v21.1.0 endpoints](https://github.com/SlimeVR/SlimeVR-Server/blob/v21.1.0/server/desktop/src/main/java/dev/slimevr/desktop/Main.kt#L200-L238), [ProtobufBridge](https://github.com/SlimeVR/SlimeVR-Server/blob/v21.1.0/server/desktop/src/main/java/dev/slimevr/desktop/platform/ProtobufBridge.kt), [SteamVRBridge](https://github.com/SlimeVR/SlimeVR-Server/blob/v21.1.0/server/desktop/src/main/java/dev/slimevr/desktop/platform/SteamVRBridge.kt), driver [client](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/bridge/BridgeClient.hpp), [transport constants](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/bridge/BridgeTransport.hpp), [framing](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/bridge/BridgeTransport.cpp#L76-L143) and [proto3 schema](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/bridge/ProtobufMessages.proto).

1. Host `\\.\pipe\SlimeVRDriver` duplex; the driver connects as client. Reserve the first instance, deny remote clients and restrict access to the current user. Fail on an occupied endpoint. `SlimeVRInput` is the separate feeder path; the official server disables its feeder for driver protocol ≥2. Leave it and `SlimeVRRpc` alone.
2. Frame one `messages.ProtobufMessage` per **little-endian u32 total byte count including the four-byte header** plus protobuf payload. Cap total at 1,024 bytes (1,020 payload). Reject totals ≤4, oversize, malformed payloads and truncated streams. Buffer until the full total is present; drain multiple frames per read. Use one serialized writer and submit each frame together. The reviewed receiver compares available bytes with `size - 4` before skipping the header; a short read near the end can cause a reset. Handle reconnects even with whole-frame writes.
3. After SteamVR initialization the driver advertises `Version.protocol_version = 2`. Golden frame: `08 00 00 00 32 02 08 02`. This is a one-way announcement; the [driver dispatch](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/VRDriver.cpp#L367-L418) expects no version acknowledgement. Device traffic can race it. Drain input immediately, withhold registration and output pending an exact match, and report absent or incompatible versions. This policy is stricter than upstream's mismatch warning.

| Envelope tag | Semantics and proposed handling |
|---|---|
| 3 `TrackerAdded` | Fields 1–5: sender-local int32 ID, stable serial, display name, integer role, manufacturer. Maintain separate maps per direction. Reannounce each enabled output on a new connection before any pose. Keep IDs and serials stable per role; [the driver reuses devices by serial](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/VRDriver.cpp#L445-L484). Never reuse physical identifiers. |
| 1 `Position` | ID 1; optional float XYZ 2–4; float quaternion XYZW 5–8; optional source 9 (`NONE=0`, `IMU=1`, `PRECISION=2`, `FULL=3`); optional linear velocity XYZ 10–12. Send complete XYZ including explicit zeros and a finite unit quaternion. Initially omit velocity (driver zeros it) and source as in the basic server pose path. No sample time or angular velocity field. |
| 4 `TrackerStatus` | ID 1, status 2: `DISCONNECTED=0`, `OK=1`, `BUSY=2`, `ERROR=3`, `OCCLUDED=4`; optional metadata and confidence. Every accepted position makes a tracker connected and valid. Drop queued stale poses **before** invalidating. Use `BUSY` during calibration or temporary loss and `DISCONNECTED` on disable or orderly exit. Resume with a fresh pose; `OK` alone can revalidate the old one. |
| 5 `Battery`, 2 `UserAction`, 6 `Version` | Battery carries ID, level and charging state. Omit synthetic battery reports. Ignore unsolicited actions and unknown cases; never interpret them as commands. `PingPong` is defined outside the envelope's `oneof` and cannot be sent as a case. |

[Driver input loop](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/VRDriver.cpp#L98-L307): `GetRawTrackedDevicePoses(0)` followed by processing and a 2 ms sleep, with no guaranteed rate. It skips `slimevr` and `standable`, reports device indices as IDs, and can send rotation-only fallback as `OCCLUDED`/`IMU` **with XYZ present**. Accept only announced, fresh `OK`/`FULL` anchors: HMD index 0 role 19 and explicitly selected hands 11/12. Reject ambiguous devices and feedback from virtual outputs. Clear old anchors on status loss, ID reassignment or EOF.

Follow the official server's input-paced updates: consume the latest coherent solve once per new input batch. Keep control messages ordered, coalesce poses by ID, bound queues and run expiry independently of incoming traffic. Timestamp receipt on the solver's monotonic clock. Proposed initial anchor timeout: 100 ms. On a stalled writer stop queuing, report failure and reopen with fresh state. A broken pipe prevents sending final status; verify runtime behavior before promising that a crashed server clears trackers.

### Activation and identity hazards

The [default device pose](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/IVRDevice.hpp#L45-L55) can be valid at the origin. [Position and status handlers](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/TrackerDevice.cpp#L42-L152) can discard messages before activation. No activation acknowledgement exists in protocol 2. Gate registration on a valid solve, repeat fresh positions and verify activation races and invalidation delivery before live use. A single BUSY may be lost during activation. Retain identical role, ID and serial across reconnects because serial reuse can leave old ID mappings.

Status is sent on changes, so retain it independently of pose age. Generic handed trackers can report the same role; require explicit selection by serial in addition to role. The mock fixes those identities locally. A production client must request the user's selection and keep it private.

## Coordinate contract

[Valve OpenVR v2.18.4 driver API](https://github.com/ValveSoftware/openvr/blob/v2.18.4/docs/Driver_API_Documentation.md) and [client header](https://github.com/ValveSoftware/openvr/blob/v2.18.4/headers/openvr.h) use metres, right-handed +X right, +Y up, −Z forward. Use active rotations, column vectors, quaternion products applied rightmost first. Map fields by name: glam/protobuf XYZW, OpenVR quaternion struct WXYZ. No axis reflection. [Solver::step](../src/skeleton.rs) already converts live IMU axes and [Motion Lab](solver.md) calibrates neutral rotations. Never apply the −90° X correction to OpenVR inputs or solved outputs.

**Raw to bridge.** Let `R` be raw tracking space, `B` the pipe frame, `t` and `θ` the driver's cached standing universe translation and yaw, and `Y(a)` a right-handed +Y rotation in radians. The [input conversion](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/VRDriver.cpp#L235-L279) and [output world-from-driver fields](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/TrackerDevice.cpp#L92-L118) implement:

```text
pB = Y(-θ) (pR + t)        qB = Y(-θ) qR
pR = Y( θ) pB - t          qR = Y( θ) qB
```

The driver owns both operations. Without a resolved universe the initial mapping is identity. The loop looks up standing data when the universe ID changes or no mapping exists; a failed replacement may leave a cached transform. Protocol 2 carries neither universe ID nor a live chaperone matrix. Treat `B` as the shared frame for this connection; avoid assuming that it always equals the application's current standing origin.

**Solver to bridge (proposed).** `S` is the neutral solver frame. During a stationary neutral reset, face forward with head and torso aligned. Project `qB_head (0,0,-1)` onto XZ and normalize to `f`; defer if nearly vertical. Freeze `A = Y(atan2(-f.x, -f.z))` and origin `o = (pB_head.x, 0, pB_head.z)` for this calibration. A later head turn must not rotate the body. For device-local offsets `d` from tracked origin to anatomical target, convert each synchronized HMD/controller sample before solving:

```text
anchorS = inverse(A) (pB_device + qB_device d - o)
```

Use zero offsets as a documented initial approximation; measure headset-to-skull and controller-to-hand offsets separately. [body::solve](../src/body.rs) translates the head to this anchor, bypassing its estimated floor, then solves hand IK. Do not add headset translation again. Invalidate all body outputs on lost head tracking; drop only the affected hand target on controller loss. Reset alignment along with solver calibration after a board epoch change, bridge reconnect or explicit recenter.

For solved joint `jS`, solved segment rotation `sS`, segment-local tracker offset `b` and fixed tracker-to-segment orientation `C`:

```text
pB_tracker = o + A (jS + sS b)
qB_tracker = normalize(A sS C)
```

Begin with `b=0`, `C=identity`; verify the expected tracker axes in the target application. Preserve quaternion sign continuity. If velocity is added later, rotate by `A` only for a fixed origin and reset derivatives on discontinuities. Avoid adding prediction to the solver's existing bounded lead.

Initial [roles](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/src/TrackerRole.hpp): waist 1 = pelvis/hip, left/right foot 2/3 = ankle/foot. Later chest 4 = chest/limited chest; knees 5/6 = knee/limited thigh. Use a stable project-specific serial per side and role. Require fresh contributing segments; withhold unsupported roles, including foot orientation inferred solely from the hip. The reviewed `Frame.joints` contains points, which lose axial twist. Export the actual constrained rotations and their input validity from the same solve before enabling output. Raw `--publish` orientations and `--skeleton` positions alone cannot establish six-degree-of-freedom parity.

## OVR coexistence

- [OVR Advanced Settings](https://github.com/OpenVR-Advanced-Settings/OpenVR-AdvancedSettings/blob/856f1cf95b2e1700c593ad36fe24b23f0a87f1e6/Readme.md) supports space drag and turn. Its [move-center implementation](https://github.com/OpenVR-Advanced-Settings/OpenVR-AdvancedSettings/blob/856f1cf95b2e1700c593ad36fe24b23f0a87f1e6/src/tabcontrollers/MoveCenterTabController.cpp) writes working standing/seated transforms and previews them. Leave that adjustment to SteamVR. If `L` maps raw to current application standing space, expect `pApp = L(Y(θ)pB - t)` for all devices. Applying the overlay offset in the solver as well would double movement. Test the preview path separately from a room setup change. For diagnostics only, compare simultaneous raw and standing observations with `GetRawZeroPoseToStandingAbsoluteTrackingPose`; never mix standing client anchors and pipe coordinates directly.
- [OVR Toolkit](https://store.steampowered.com/app/1068820/OVR_Toolkit/) provides desktop overlays. Test focus, visibility and frame timing while it runs. No private overlay API, controller emulation or input interception is required for the proposed bridge.
- [OpenVR Space Calibrator](https://github.com/hyblocker/OpenVR-SpaceCalibrator) aligns distinct tracking systems, including continuous alignment with a headset-mounted tracker. Synthetic trackers derived from the headset already share its frame. Exclude them as calibration references and targets. Validate mixed hardware separately; stop if another driver transforms only one side of the chain. None of these coexistence cases has been verified here.

## Validation gates

1. **Offline protocol.** Use a mock peer on a private test pipe. Check the version bytes above against an independent protobuf decoder. Split at every byte, concatenate frames, test zero-valued optional fields, lengths 0–4/1,024/1,025, bad protobuf, EOF, pre-version poses, version mismatch, ID collisions across directions, repeated adds, stalled reads and reconnects. Require zero premature registrations, bounded memory, no stale replay and one logical device per serial.
2. **Offline geometry.** Test identity, ±90° yaw, pitch, roll, `q` versus `−q`, nonzero offsets and asymmetric limbs. With `θ=π/2`, `t=(1,0,0)`, `pR=(0,1,0)`, expect `pB=(0,1,1)`. With `A=Y(π/2)`, solver forward maps to bridge −X. Require round trips within 0.1 mm and 0.01° after float serialization. Verify exact head anchoring, hand reach limits, independent head turns, loss and neutral reset. Use synthetic timed anchors; [SVN1 lacks external anchors](solver.md).
3. **Authorized observation only.** Record runtime and driver versions, active origin and overlay modes. With official server closed and an already enabled driver, accept input without sending adds. Compare bridge HMD and hand poses against a read-only OpenVR observer at matched times. Test tracking loss, same-universe recenter and restart. Require rotation-only fallback to invalidate positional anchors and timed-out input to expire within 100 ms plus one tick.
4. **Separately approved live output.** Record prior role settings and agree on restoration first. Start with waist, then feet. Verify generic tracker count, side, role persistence after restart, no feedback and stable serials through reconnect. Repeat [physical baseline](validation.md) stillness, turns, squat and stepping with overlays off, then each alone and together. Test a known 0.25 m drag, 30° turn and reset while stationary. Expect one common transform; compare HMD-relative waist and foot poses before/after (proposed maximum change 1 cm and 1° above baseline jitter). Check seated and standing origins separately.
5. **Failure and timing.** Interrupt a sensor, HMD, pipe and solver independently; check invalidation, recovery and duplicate devices in SteamVR and the consuming app. Compare official and prototype runs separately on the same hardware. Report median/p95/p99 receipt-to-write time, pose gaps, queue drops, invalid intervals, stationary jitter and frame timing. These host intervals exclude sensor sampling and display latency. Stop on unexplained offsets or frozen valid poses. End with disconnects, close the pipe, verify previous settings and return control to the official server.

## Reuse and distribution

Keep this an independent protocol implementation. The driver repository includes [MIT](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/LICENSE-MIT) and [Apache-2.0](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/blob/v6.0.0/LICENSE-APACHE) terms; the schema and role header specifically carry Eiren Rain's MIT notice. Preserve copyright and permission text with copied or substantially derived material, including schema distributions; audit generated bindings and runtime dependencies separately. For Apache-covered material retain applicable notices, supply the license, mark changes and carry required NOTICE attribution. Check per-file exceptions in the [upstream audit](audit.md).

Valve's [OpenVR SDK license](https://github.com/ValveSoftware/openvr/blob/v2.18.4/LICENSE) requires notice, conditions and disclaimer retention for source and reproduction in binary distribution materials, with no implied endorsement. It grants no general redistribution rights to SteamVR, third-party profiles or models. Treat OVR Advanced Settings (GPL-3.0) as an external application; copying or linking its code requires a separate distribution and source-obligation review. Check Space Calibrator's [component licenses](https://github.com/hyblocker/OpenVR-SpaceCalibrator/blob/develop/LICENSE) individually. Do not bundle proprietary overlays or assume permission to use upstream branding. Project licensing and binary redistribution remain release decisions.
