# Phase 2: standalone server

## Running and assigning trackers

Close SlimeVR Server before using port 6969. Only enable the listener on a trusted private network. Incoming tracker discovery is unauthenticated. This project makes no firewall changes. No credentials or hardware changes are required.

```powershell
$app = ".\target\release\SlimePanda.exe"
& $app serve --seconds 120 --capture captures/session-01.svr
& $app replay captures/session-01.svr
& $app evaluate captures/session-01.svr
```

Start trackers after `serve`. Confirm board IDs by turning on one board at a time. When the server stops, use the actual board and sensor numbers from your dashboard:

```powershell
& $app assign 1 0 chest
& $app assign 2 0 left_thigh
& $app assign 2 0 -
& $app serve --seconds 60 --json
```

The third command clears the second assignment. Labels are user-supplied, unique, and separate from official SlimeVR settings. Use `--state <directory>` on both commands for a separate registry. `devices.json` stores up to 64 MACs in board-number order plus sensor roles. Slots persist across restart and IP or port changes. Back up the file before manual changes. The server locks its registry, rejects invalid JSON and updates by renaming a temporary file. Choose a fresh directory for an isolated test. Avoid sharing the registry. The first discovery of each MAC queues a save; wait for the dashboard before stopping.

Omit `--seconds` to run until interrupted. On Windows, Ctrl+C or Ctrl+Break requests an orderly `serve` shutdown. Elsewhere use `--seconds` for an orderly stop. The recording path must be new. `--bind 127.0.0.1:0` confines testing to this PC and chooses an unused port. `--publish 6970` optionally sends one JSON `Snapshot` per board with sensors per tick to `127.0.0.1:6970`. This includes `board`, monotonic `us`, `online`, battery, signal, RTT, stats and `poses`. A pose carries sensor ID, status, age, confidence, estimated rate, jitter and XYZW in device coordinates. Only `live` has a non-null orientation. Consumers must also expire old snapshots if the stream stops. Dashboard `--json` contains the `roles` lookup under keys such as `1:0`. Pose output is local UDP, best effort, with no SteamVR bridge.

## Shutdown and optional tick profiling

The Windows console callback only sets a flag. At the next tick the server requests receiver shutdown. The receiver closes its queues on exit; healthy writers drain accepted updates and the recorder flushes `END <dropped_records>`. Wait for process exit before reading files. The last dashboard is best effort and can predate the final packet. The server joins all four workers and reports failures together. A disconnected capture queue stops the session; a full queue still drops only that record.

The receive socket uses 25 ms read and write timeouts. Disk, dashboard output and other outstanding work can delay exit indefinitely. Closing the console, forced termination, process crashes and storage failures can still leave incomplete files. The callback applies only to `serve`; `record` is unchanged.

`serve --profile` adds per-report timing to the dashboard. With `--json` the optional `server.profile` object contains:

- `ticks`: ticks executed in this interval, including a possible short final interval.
- `delay_p99_us`: nearest-rank p99 of elapsed time past the scheduled deadline at state-lock acquisition. `skipped` sums whole 2 ms deadlines missed at that point.
- `work_p99_ns`, `work_max_ns`: elapsed time from before acquiring the lock through snapshot generation, optional model update and pose publication. This includes lock contention and scheduling interruptions. It excludes deliberate sleep, report formatting, percentile calculation and background work.

### Offline verification

```powershell
.\dev.cmd test --offline --locked --bin SlimePanda server::
.\dev.cmd test --offline --locked --bin SlimePanda server::tests::profile_overhead -- --ignored --exact --nocapture
```

The benchmark alternates profiling off/on order for three warm-up pairs and 21 measured pairs. Each batch runs 5,000 virtual ticks, ingests one decoded synthetic rotation into six boards every fifth tick, and snapshots all boards every tick. Profiling includes clock reads, sample storage and ten percentile reports. There is no sleep, socket, registry, file I/O, solver or dashboard rendering in the timed batch. Wall-clock timings vary with host load; these measurements cannot predict live throughput.

Windows debug run, December 23, 2026: median **4.8794 ms off**, **5.4608 ms on** per batch, a difference of **116.3 ns/tick** (11.9% of this synthetic workload). All six focused tests passed, including queue saturation, ordered drain and footer, flush failure, worker panic, synthetic console events and profile reporting. Console events were passed directly to the callback. OS event delivery, handler registration, live shutdown latency and physical storage were untested.

The release build measured **0.4981 ms off** and **0.7226 ms on** per
5,000 ticks, a median difference of **44.9 ns/tick**. Repeat the command
above with `--release` before `--bin`. Profiling remains opt-in.

### Combined recording and Motion Lab stress tests

```powershell
.\dev.cmd test --release --offline --locked --bin SlimePanda server:: -- --test-threads=1
.\dev.cmd test --release --offline --locked --bin SlimePanda server::stress::combined_timing -- --ignored --exact --nocapture
```

Six virtual boards send type 17 rotations at 100 Hz each. They hold still
for one second, then turn together. The harness decodes packets, updates
the boards, takes 500 Hz snapshots and runs the body solver every tick.
It mirrors the viewer-only path in `Live::update`: serialize a `Frame` to
JSON every 16 ms and replace the single unread frame. It checks the final
timestamp, input age and hip rotation, tracking status, segment count and
each board's published update count.

| Recorder | Virtual time | Rotations published | Recorded | Dropped | Frames serialized | Dashboard reports skipped |
|---|---:|---:|---:|---:|---:|---:|
| Concurrent | 3 s | 1,800 | 1,800 | 0 | 188 | 2 |
| Paused until sender closes | 10 s | 6,000 | 2,048 | 3,952 | 625 | 9 |

Both cases leave the one-slot dashboard unread until shutdown. The first
report survives. The concurrent batch fits entirely in the capture queue
even if the OS delays the worker. The paused case forces saturation without
sleeping. After closing the sender, the test joins the recorder and compares
the complete in-memory SVN2 stream against the accepted packets in order,
including the exact `END` count. A separate short-write test exhausts a
16-byte sink mid-record and checks that the worker error and subsequent
disconnect are reported without counting a queue drop.

The timing test runs one warm-up and 11 measured batches per case. Wall
time includes worker startup, tick assertions, buffered recording to RAM,
drain and join. It excludes final JSON and capture verification. There are
no sockets, physical devices, disk writes, browser drawing or real-time
pacing. The two workloads have different durations and record counts;
these measurements cannot establish live frame rate or shutdown latency.

Windows release, December 23, 2026: the concurrent batch took **3.3739 ms**
median (3.3155–3.4630 ms); the paused batch took **11.3449 ms** median
(11.0776–11.4591 ms). All nine active server tests passed. The combined
timing test passed separately.

## Implementation and thresholds

- `protocol.rs` decodes types 3, 10, 12, 15, 17, 19, 22, 23, 100 and 101 for the server. The v0.7.4 handshake uses a fixed zero and leaves the first real sequence free to start at zero. Require a nonzero, non-broadcast six-byte hardware ID. The recorder-only command still accepts anonymous devices. Handshake resets sensor state and replaces a previous endpoint; delayed data from the old endpoint is ignored. Like other unauthenticated discovery protocols, a spoofed handshake can disturb a session.
- `server.rs` handles UDP receive on its own thread, with heartbeat and matching 32-bit ping echoes roughly every 500 ms. RTT is measured round trip. Echoes do not advance tracker sequence counters. `online` requires an accepted board datagram within one second. A new handshake allows reboot numbering. A late or duplicate rotation cannot advance liveness or overwrite an orientation.
- Sequence guard: a corrupt far-forward sequence or an old-epoch straggler after a handshake no longer locks the board out. A forward jump over 2^32, or over 64 within the first 250 ms (arrival clock) after a handshake, is refused once and accepted only when the next datagram continues from it; in that window a packet more than 16 below the high-water mark is refused once as late and taken as a new epoch only when a second datagram follows within 16 sequence numbers with none accepted in between. The window was 32 datagrams and a lone far-behind datagram reset the mark (docs/connectivity.md section 3). Rollback: revert the commit "Time-bound the post-handshake sequence window, add sender-stamp study" (it also removes the test-only stamp study), which restores the 32-datagram rule; reverting the earlier commit that adds `sequence_ok` removes the guard altogether.
- `tracking.rs` owns one latest value per sensor. The publisher targets 2 ms ticks, skipping missed ticks. Each new pending rotation replaces its predecessor; `coalesced` counts replacements. A gap over 50 ms triggers a two-millisecond quiet wait capped at six milliseconds from the first returning sample. A pose becomes `stale` after 100 ms, unless the optional liveness rule (`Board::liveness`, default off, [stillness](stillness.md) section 7) holds a still sensor while heartbeat replies arrive (hold 130 ms after the newest reply, never extrapolated, released at once on a rotation, handshake, sequence hole or missed replies). A sensor error clears its last value. These conservative thresholds are experimental: stationary firmware can suppress updates, so stale data alone cannot establish a freeze.
- Rate and jitter use exponential averages of intervals from 1–50 ms. Confidence decays with arrival age and jitter. It describes freshness only. There is no tracker sample clock in normal type 17 packets. Host receive time cannot establish original sample age, absolute clock synchronization or one-way latency.
- A short shared-state lock protects ingestion and tick snapshots. Separate threads handle dashboard formatting, registry writes and optional capture. Capture capacity is 2,048 packets. Saturation drops recording data and increments `dropped_records` without blocking tracking. Dashboard counts `malformed` frames and UDP send failures. `ingress_p99_us` is the per-report 99th percentile of up to 100,000 timings from userspace receipt through ingestion, excluding ping echoes, network travel, socket backlog, tick wait and rendering.
- `evaluate` advances the same sensor logic using recorded host times at virtual 500 Hz. `published` counts distinct updates selected, independent of repeated snapshots. Phase 1 recordings omit sensor status, battery and ping, so evaluation only models rotation delivery, sequence ordering and handshake resets.

## Evidence from this PC

Rust 1.100.1 MSVC release, December 23, 2026. The 12-test suite includes real loopback sockets, identity persistence after reversing connection order, port migration, RTT echo, stale expiry, recording, battery, multi-sensor publication, failed sensors and burst recovery.

| Scenario | Observed |
|---|---|
| 24 loopback boards, 100 Hz each for 2.5 s | 6,000/6,000 rotations ingested and selected. Last reporting interval ~499.9 Hz, ingress p99 3 µs. No per-tick network export during this stress test. |
| Six-board clean 60 s replay | 6,000 distinct updates per sensor |
| Same input with 200 ms delivery stall | 5,980 per sensor. The 21 simultaneous samples became one current orientation, with 20 replacements and zero sequence holes. |
| Every twentieth packet omitted | 5,700 selected and 300 sequence holes per board |
| Sequence 1,3,2,3,4 | Both implementations accepted 1,3,4. Rust counted one forward hole, one late arrival and one duplicate. |

### Offline reference benchmark

The helper invokes only the official `UDPProtocolParser` and `UDPDevice`, with no connected tracker objects or server startup. Installed JAR SHA-256 `CE0BAF6C99AC77A20C2680A51DB2C93A30E9B51167B3C2D65F57FCB5D1C60DC1`. Both workloads use 36,000 big-endian type 17 identity rotations per run, ten warm-ups and 51 measured iterations. On this PC the official JVM parser and sequence check took median **0.991 ms**, p95 **1.413 ms** per batch; Rust decoding **plus** board/sensor state updates took median **1.631 ms**, p95 **1.679 ms**. The workloads differ in state handling and runtime. These results cannot rank complete servers or tracking accuracy.

```powershell
$jar = 'C:\Program Files (x86)\Steam\steamapps\common\SlimeVR\slimevr.jar'
$jdk = 'C:\Program Files\Unity\Hub\Editor\6000.7.1f1\Editor\Data\PlaybackEngines\AndroidPlayer\OpenJDK'
& "$jdk\bin\javac.exe" -proc:none -classpath $jar -d target tools/Reference.java
& "$(Split-Path $jar)\jre\bin\java.exe" -classpath "target;$jar" Reference
.\target\release\SlimePanda.exe wire-bench
.\dev.cmd test --release --locked -- --nocapture
```

### Remaining validation

No physical tracker session was run. Confirm stationary suppression, sensor count, sustained motion, reconnects and behavior on the actual Wi-Fi network using the [recording protocol](validation.md). Repeat with the installed server separately and synchronized motion references. An eight-hour soak, CPU/memory targets, absolute end-to-end latency and improvements in VRChat remain unverified. [Phase 3](solver.md) adds optional prediction, calibration and pose solving. The Phase 2 raw orientation output is unchanged.

## Enabling the liveness rule (not done: `src/server.rs` is edited elsewhere)

Two changes in `src/server.rs`, nothing else:

1. Poll every 100 ms instead of 500 ms: in the loop around line 101 change
   `if now - last_poll >= 500_000 {` to `if now - last_poll >= 100_000 {`. This also raises
   the ping echo rate to 10 per second per board (40 bytes each way per poll).
2. Where the server creates a `Board`, set the option, for example
   `board.liveness = Some(Liveness::RECOMMENDED);` (import `crate::tracking::Liveness`;
   remove `#[allow(dead_code)]` on `RECOMMENDED` in `src/tracking.rs`). The poll period must
   match `cadence_us`, or a held sensor lapses between replies.

Results and tuning: [stillness](stillness.md) section 7. Rollback: revert both edits; with
the option left at `None` the 100 ms poll alone only adds traffic. Untested live: no
`serve`, tracker or network run was made.
## Experimental server options (24 December 2026)

All are off by default. Each has simulated evidence only; none has been tried with real trackers.

| Option | What it does | Needs | Evidence |
|---|---|---|---|
| `serve --stillness` | Keeps a still tracker live while it answers heartbeats; polls every 100 ms instead of 500 ms | nothing new; about 0.4 kB/s more traffic each way per tracker | docs/stillness.md |
| `serve --calibration axis-gated` | After the neutral pose, refines leg alignment from normal walking; keeps neutral when the data is unclear | walk a few steps after calibrating | docs/calibration.md |
| `serve --still-bias` | Removes tracker yaw drift while the whole body and the headset are still | a `head_yaw` value (radians about +Y) in the `--anchors` JSON | docs/drift.md |

Without `head_yaw` in the anchor input, `--still-bias` changes nothing. Rollback for each: leave the option off.
