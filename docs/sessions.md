# Synchronized synthetic replay

`session-demo` writes a local fixture. `session-check` reads it, runs the
solver and a protocol-2 peer in memory, and prints a JSON summary. Neither
command opens a socket, consults the registry or contacts SteamVR. `serve`
and `record` continue to write SVN2. The existing packet commands accept
SVN1 and SVN2; use these separate commands for SVN3.

```powershell
.\target\release\SlimePanda.exe session-demo target/eight.svr --feet
.\target\release\SlimePanda.exe session-check target/eight.svr --output target/eight.jsonl
```

Use new output names. Optional `.jsonl` or `.html` export runs a complete
validation and simulation before opening the output, then replays the same
file handle and compares summaries. Exports sample the first 2 ms tick at
or after each 60 Hz target (integer microseconds). Short faults can fall
between frames. An I/O failure during export can leave a partial file.

## SVN3 synthetic, first revision

Each line ends in LF or CRLF. Start with `SVN3 synthetic`, then one JSON
object with `algorithm` (`panda-0.3.5-neutral-v1`), `tick_us` (2000),
`device_axes` (true applies the device coordinate conversion), `roles`
(unique `[board,sensor,role]` triples, 1–13 assignments) and `dimensions`
in metres. The generator embeds all dimensions. Board numbers are local
to the file. A different algorithm or clock requires explicit support.

Subsequent lines are JSON objects with `event` and these fields:

| Event | Data and effect |
|---|---|
| `packet` | `packet`: normalized SVN2 packet including receive time `us`. |
| `anchor` | `us`, `observed_us`, `device` (`head`, `left`, `right`), driver-space `position` in metres and unit `xyzw`. A selected OK/FULL observation. |
| `lost` | `us`, `device`: clear that observation and signal BUSY. |
| `reset` | `us`: clear calibration, alignment and observations, retaining packet sequence and sensor health. |
| `clock` | `us`: advance through silence, including timeout checks. |

Finish with `END N`, the recorder drop count. Use zero for comparisons.
Times are relative microseconds. Apply events in file order through each
tick from zero, stopping at the first tick covering the last event.
Arrival times cannot decrease. Per-device observation times cannot go
backward, precede a reset or loss, or exceed arrival time. A delayed pose
ages from observation. IMU packets have no independent sample clock.
Limits: 512 MiB, lines below 1 MiB, four million events, one hour from
zero, 180 seconds for HTML. This format has no hardware identifiers or
wall clock. Body measurements and motion can still be sensitive. Only
synthetic data is supported.

## Regression fixture

Type-100 bundles are decoded before serialization. Boards transmit at
100 Hz with 1 ms offsets. The left leg bends, the right shin signals a
fault, then the left shin and hip lose updates separately. Hand inputs
exercise explicit loss and silent expiry. A head pose arrives 120 ms late.
A reset at 1.8 s precedes a second neutral calibration. A final clock at
2.85 s tests expiry with no new packets.

| Metric | Six boards | Eight boards |
|---|---:|---:|
| Packets | 1,591 | 2,133 |
| Anchored ticks / 1,426 | 849 | 847 |
| First / second calibration (ms) | 516 / 2,316 | 518 / 2,318 |
| Positions: hip, left foot, right foot | 140, 0, 0 | 140, 132, 135 |
| Valid to BUSY transitions | 4, 0, 0 | 4, 5, 5 |
| Registrations and matching disconnects | 1, 0, 0 | 1, 1, 1 |

`busy_retries` counts repeated BUSY messages separately. `hand_ik_ticks`
uses left/right order. Mock pose checks compare decoded output with the
bridge candidate (0.1 mm and 0.01° tolerances). Geometry tests separately
check neutral pelvis height and knee bend. These checks exercise software
consistency. They cannot establish physical tracking error, driver
activation safety, crash invalidation or real-time scheduling.

## Fault equivalence with the soak paths

Tests in `src/bridge/timeline/faults.rs` and `equivalence.rs` generate SVN3
sessions from the schedules that began in `soak` and `soak::network`, then
compare the SVN3 player against the old paths. A session file holds arrival
times only. The generator keeps true source times, so an estimator can never
see them. Generated sessions set `device_axes` to false because soak boards
report solver-space rotations.

| Check | Result |
|---|---|
| Nine silence schedules plus the 3,500 ms blackout (seed 42, 2 cycles, sharp turn) | Every counter in the old `trial_at` profile matches: random, blackout and suppressed sends, late and duplicate rejects, scored and available ankles, outage and post-outage windows, turn pairs, strict turn pairs, worst recovery. Examples: 240/280 suppressed at 50/150 ms heartbeats, 390/600 and 270/700 window ankles. |
| 18 loss, delay and duplication profiles, plus seven delayed outage shapes (15% loss, 0 to 40 ms delay) | Same counters match. Combined 30% loss: 1,759 late and 44 duplicate rejects, 14,868 of 16,600 ankles. |
| Per-tick drive of the same records without SVN3 text | Board rows (status, age, confidence bits) are identical on every tick. Rotations differ by at most 1.1e-16 (SVN3 normalizes quaternions). Joints differ by at most 9e-13 mm. Eligibility is identical. |
| `soak` fault script (20 queued arrivals at one timestamp, sequence holes, restart, sensor error, head silence 8,000 to 8,200 ms) | Ticks 10,000, reconnects 2, holes 40, duplicates 2, late 2, coalesced 40, expired 4, invalidations 6 and the per-tick waist and leg eligibility all match `soak::run(2)`. |
| Hand loss (explicit loss at the same microsecond as other anchors, silent expiry, 120 ms delayed sample) | Board outcomes and leg eligibility equal the hand-free run. Hand IK ticks are 9,444 left and 9,458 right of 10,000. |
| Reset at 9,000 ms | Packet counters equal the run without a reset. The waist is withheld for 288 ticks (576 ms) instead of 33, and calibration completes again at 9,510 ms. |
| Silence after the last packet | Ending board traffic at 3,500 ms with a final `clock` gives the same eligibility, positions and invalidations as the in-stream blackout. The waist expires at 3,590 ms. |

Where they cannot match:

- `soak::run` stalls its writer for 25 ms per cycle (`blocked_ticks` 50).
  It delivers 1,780 positions over two cycles; SVN3 has no transport stall and
  delivers 1,784. Invalidations agree at 6.
- The network trials never publish, so mock wire results for them come only
  from SVN3 (six boards, so only the waist registers).
- RMS, peak and source-age scores need the true reference and source times.
  They stay in `soak::network`. Only counters that depend on arrivals are
  compared.
- Neither old path drives hands or `reset`; those checks compare SVN3 against
  the same session without them.

### CMU motion capture

When `target/cmu-validation/` holds the pinned clips (docs/pose-validation.md),
`cmu_clips_under_packet_faults_match_a_direct_drive` converts a clip to the six
leg and torso boards (a one-second neutral approach, then 120 Hz frames
interpolated onto 2 ms ticks). It applies the same loss, delay, duplication and
outage generator as the synthetic sessions, with a fixed head anchor, and
compares the SVN3 player with a direct drive of the same records. Without the
clips the test prints a skip. Nothing is tuned on a clip.

Clips `02_01` (3.9 s) and `01_07` (30 s, capped) run under four fault schedules
each: clean; 15% loss and 0 to 40 ms delay with an all-board outage at 2,000 ms;
a moving-thigh outage; staggered thighs with 5% loss and 0 to 20 ms delay.
Board rows are identical on every tick, eligibility is identical, joints differ
by under 1e-6 m, and accepted packets equal the simulator's source-order count.
On `01_07`, 28,387 of 30,000 leg ticks stay eligible under the all-board outage
with 2,141 random and 540 outage drops, against 29,500 clean. Replay ran at
about 500x real time (30 s of virtual time in 0.057 to 0.060 s, release build,
player and observers only; generation and encoding excluded).
