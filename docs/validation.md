# Measurement design and baseline

## Architecture and scope

`crates/panda-protocol` checks wire boundaries and normalizes rotations. `src/main.rs` assigns an ordinal to each peer endpoint in `record` and provides the simulator, playback and benchmark commands. `src/recording.rs` handles persistence. `src/report.rs` consumes recorded time deterministically. The simulator enters at the normalized packet boundary. Separate wire tests cover full and compact bundles, malformed data, quaternion validation and a loopback UDP session.

Legacy `.svr` files start with `SVN1 live` or `SVN1 sine` and a newline. Each subsequent JSON line represents one decoded datagram:

```json
{"us":10000,"board":1,"seq":2,"kind":17,"rotations":[[0,[0,0,0,1]]],"rssi":null}
```

`us` is host receive time in microseconds from start. `rotations` contains sensor ID and unit XYZW in device coordinates. Other frame types may give empty rotations. This format intentionally omits acceleration, calibration, raw bytes, HMD/controller poses and wall-clock time. A peer changing port gets a new ordinal. Match boards across physical runs manually before comparing.

### SVN2 (0.3.5)

New files start with `SVN2 live` or `SVN2 sine`. The same JSON records add `metadata`, for example `{"battery_percent":75.0,"sensors":[[0,2]]}`. Each pair is sensor ID and status (1 means OK). Status changes apply before same-packet rotations in `evaluate` and `solve`. `replay` measures received rotations even when unusable. Ping echoes are excluded from sequence analysis. Neither format includes hardware IDs, anchors, reset events or mounting profiles. Preserve role maps and dimensions separately.

The last line is `END N` followed by a newline. N counts recorder queue drops. Nonzero N causes a warning on stderr; exclude those runs from network-loss comparisons. A missing terminator causes rejection. This detects interrupted writes only; it cannot detect arbitrary edits or upstream loss. Use a timed session to close cleanly. Replay accepts up to 512 MiB, four million packets, lines below 1 MiB, board IDs 1–64 and nondecreasing times. Split longer experiments into separate sessions.

### Streaming replay

`evaluate` and `baseline` retain board and sensor state while reading one
packet at a time. Even a short baseline analysis validates the entire file
before reporting, including the final drop count. `replay` and `compare`
retain 64-bit sensor intervals for exact nearest-rank p95 gap selection.
They release those intervals after each report. Memory for these commands
still grows with interval count. `bench` deliberately loads every packet
once to isolate repeated in-memory analysis from file I/O.

`play` and `solve` first scan the complete capture, then rewind the same
file handle. This doubles parsing work but rejects interrupted captures
before timed output, registry access or export. On Windows, the reader
allows other readers and denies concurrent write/delete access. A second
pass I/O failure can still interrupt an export. The solver holds one
lookahead packet, consumes all arrivals up to each 2 ms tick in file order,
then advances the solver, including two final drain ticks. The 60 Hz
export cadence, one-hour solve limit and 180-second HTML limit remain.

Release memory check on Windows x64, using the same synthetic file before
and after the streaming change:

```powershell
.\target\release\SlimePanda.exe simulate target/stream-cycle.svr --seconds 600 --drop-every 17 --noise-deg 0.4 --stall-ms 180
.\target\release\SlimePanda.exe evaluate target/stream-cycle.svr
.\target\release\SlimePanda.exe replay target/stream-cycle.svr
.\target\release\SlimePanda.exe baseline target/stream-cycle.svr
```

| Command | Before (`2f105c9`), MB | Streaming, MB |
|---|---:|---:|
| evaluate | 102.80 | 5.62–5.63 |
| replay | 103.11 | 9.18–9.49 |
| baseline | 102.87 | 5.66–5.67 |

These are sampled process `PeakWorkingSet64` values in decimal MB, one
baseline run and three streaming runs per command. All nine output files
matched their corresponding baseline byte for byte on 338,826 packets.
On a separate five-second sine capture with a 150 ms stall, `solve`
matched the previous JSONL file byte for byte (266/300 frames solved).
The measurements do not establish latency, live memory usage or maximum
memory on arbitrary inputs.

### Wire through reconstruction

`.\dev.cmd test --release --locked --bin SlimePanda recording::pipeline`
checks a synthetic six-board turn and unilateral leg lift. The fixture
decodes 896 bundles per format carrying type-17 rotations, status, RSSI
and battery updates, writes SVN2 in memory, then reads it through a
seven-byte buffer. It exercises the same 500 Hz replay loop as `solve`,
including simultaneous arrivals, rejected duplicate/late status updates,
a failed shin sensor, a gap on the other shin, expiry and recovery.
It checks all 753 ticks and compares four poses with independently
computed coordinates (2 mm tolerance) and knee angles (0.2° tolerance).
Full type-100 and compact type-101 inputs must produce byte-identical
serialized frames. This excludes sockets, radio,
real-time scheduling, external anchors and driver publication.

### Interpreting reports

- Board sequence numbers span all packet types. `skipped_seq` counts forward holes at arrival; never subtract later arrivals blindly. `duplicate_high` means equal to current highest sequence, `late` means lower. Both are excluded from rotation metrics. A handshake resets continuity. A terminal outage needs inspection of `last_us`; intervals require two samples.
- Sensor keys are `board:sensor`. `rate_hz` is interval count divided by elapsed time within connected segments. `max_gap_us` and nearest-rank `p95_gap_us` measure interarrival. A >50 ms gap immediately followed by a <1 ms interval increments `gaps_followed_by_sub_ms`. These thresholds flag possible backlogs. Host scheduling, disk stalls and update suppression can also affect them.
- Angular distance is twice the arccosine of the absolute normalized quaternion dot product. `rms_step_deg` measures motion between samples, including intentional movement. Use a separate still recording to evaluate stationary noise. `reference_rmse_deg` compares synthetic samples with ideal yaw at **arrival** time, over received samples only. Dropped frames have no error sample. Live ground truth is unavailable.

## Windows release baseline, December 23, 2026

The README commands generate six simulated 100 Hz streams, two seconds still followed by sinusoidal yaw. These results describe the simulator and analysis tool. No installed-server comparison or physical tracking improvement has been measured.

| 60-second input, board 1 sensor 0 | Samples | Forward holes | Max gap | Sub-ms intervals | Angular RMSE |
|---|---:|---:|---:|---:|---:|
| Clean | 6,000 | 0 | 10 ms | 0 | <0.000001° |
| Queue for 200 ms, release at 2.7 s | 6,000 | 0 | 210 ms | 20 | 0.890° |
| Drop every 20th, 2° peak disturbance | 5,700 | 300 | 20 ms | 0 | 1.414° |

The stall and clean runs both averaged 100 Hz with 10 ms p95 intervals. Only the maximum gap and following burst revealed the stall in these timing summaries. The gap includes the ordinary 10 ms between samples. The loss run averaged 95 Hz. This difference is why a single average rate cannot diagnose freezing.

After one warm-up, 100 in-memory analyses of the 36,000-packet clean input took a median **3.416 ms per entire recording**, p95 **5.008 ms**, median **94.9 ns per datagram**. This includes reference math and report construction; excludes UDP receive, disk, JSON parsing/printing, pose solving and rendering. It is unsuitable for estimating motion-to-photon latency. Repeat on an idle system when comparing revisions.

## Six-board baseline

Run `SlimePanda baseline captures/session.svr` on a completed recording. The command reads locally and prints JSON. It uses host receipt time from capture start, including any delay before the first packet. It scores only the first 120 seconds. A short recording still produces a report, with missing time counted as silence.

| Seconds | Phase | Action |
|---|---|---|
| 0–20 | `warmup` | Allow all trackers to connect and settle. |
| 20–40 | `initial_still` | Hold a comfortable neutral stance facing a fixed reference. |
| 40–80 | `turns` | Repeat comfortable turns in both directions. |
| 80–100 | `steps` | Step in place and return to the original stance before 100 s. |
| 100–120 | `final_still` | Hold the same stance and heading. |

Intervals include their start and exclude their end. Look at `boards_seen`, `boards_covered` and the per-sensor keys first. `six_board_coverage` requires at least six distinct board numbers with one continuous sensor each. A second sensor cannot substitute for a missing board. A board handshake after earlier traffic disqualifies that board, even during warmup. Sensor faults after warmup disqualify the affected sensor. Pings, late and duplicate sequences and rotations from disabled sensors do not contribute samples.

Each phase reports the longest silence including its leading and trailing edges. `covered` requires less than 100 ms of silence at a time. `max_scored_silence_us` applies the same check continuously from 20 to 120 seconds, including gaps across phase boundaries. `rms_step_deg` uses successive angles within each phase separated by 1–50,000 µs. `max_from_first_deg` is the greatest angular displacement from the phase's first sample. These statistics reflect both motion and noise.

`return_angle_deg` compares sign-aligned normalized mean orientations in the two still intervals. It requires a continuous sensor, at least two samples in each hold, no movement over 5° from either hold's first orientation within that hold, and a known zero recorder drop count. Otherwise the value is `null`, including for SVN1 files. This is full 3D orientation change. A different stance or shifted mount can change it independently of sensor drift. `six_board_coverage` alone cannot verify the movement protocol, physical board identities or recording integrity. Check `synthetic`, `recorder_drops` and `still_holds` before interpreting results.

## Validation gates and roadmap

1. **Physical baseline pending.** Confirm six boards send normal rotations, note any extensions, test rest and continuous movement separately. Record 120 seconds including 20 s warmup, 20 s still, 40 s repeated turns, 20 s stepping and 20 s still. Log visible symptoms and elapsed seconds externally. Repeat three times. Compare simultaneous board gaps with per-sensor gaps, high-water sequence counters and the RSSI timeline. A recorder-only session cannot reproduce a SteamVR-only freeze.
2. **Official comparison pending.** On identical recorded input, drive an isolated v21.1.0 test adapter with recorded time, matching axis/mounting transforms and filter settings. Synchronize HMD/controller data before pose comparisons. Avoid concurrent servers competing for port 6969. Report distributions and worst cases, including missing output and reconnects.
3. **Phase 2 software implemented.** [Server results](server.md) cover the isolated parser comparison, loopback and simulated backlog. Physical tracker validation and the full pipeline comparison remain open.
4. **Later solver work.** Add sensor-to-body transforms, reset and calibration fixtures, then compare constrained pose estimates against synchronized references. Measure still-angle error, turn delay, yaw return error and planted-foot displacement independently. Test false locking during steps. Keep stock driver and firmware through initial comparisons.
