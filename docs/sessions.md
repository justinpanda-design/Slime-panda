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
