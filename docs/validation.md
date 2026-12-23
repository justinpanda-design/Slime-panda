# Measurement design and baseline

## Architecture and scope

`src/protocol.rs` checks wire boundaries and normalizes rotations. `src/main.rs` assigns an ordinal to each peer endpoint, timestamps arrivals from a monotonic clock, writes buffered records and provides the simulator, playback and benchmark commands. `src/report.rs` consumes recorded time deterministically. The simulator enters at the normalized packet boundary. Separate wire tests cover full and compact bundles, malformed data, quaternion validation and a loopback UDP session.

Each `.svr` starts with `SVN1 live` or `SVN1 sine` and a newline. Each subsequent JSON line represents one decoded datagram:

```json
{"us":10000,"board":1,"seq":2,"kind":17,"rotations":[[0,[0,0,0,1]]],"rssi":null}
```

`us` is host receive time in microseconds from start. `rotations` contains sensor ID and unit XYZW in device coordinates. Other frame types may give empty rotations. This format intentionally omits acceleration, calibration, raw bytes, HMD/controller poses and wall-clock time. Replay loads the recording into memory. Keep sessions short for now. A peer changing port gets a new ordinal. Match boards across physical runs manually before comparing.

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

## Validation gates and roadmap

1. **Physical baseline pending.** Confirm six boards send normal rotations, note any extensions, test rest and continuous movement separately. Record 120 seconds including 20 s warmup, 20 s still, 40 s repeated turns, 20 s stepping and 20 s still. Log visible symptoms and elapsed seconds externally. Repeat three times. Compare simultaneous board gaps with per-sensor gaps, high-water sequence counters and the RSSI timeline. A recorder-only session cannot reproduce a SteamVR-only freeze.
2. **Official comparison pending.** On identical recorded input, drive an isolated v21.1.0 test adapter with recorded time, matching axis/mounting transforms and filter settings. Synchronize HMD/controller data before pose comparisons. Avoid concurrent servers competing for port 6969. Report distributions and worst cases, including missing output and reconnects.
3. **Phase 2, subject to approval.** Separate receiver from disk with a bounded channel and expose queue delay/drop counters. Add stable opt-in board mapping, protocol negotiation, reconnect/timeout states and a replay clock abstraction. Validate against physical captures including a device restart. Test fresh-sample selection versus processing a backlog using the stall fixture.
4. **Later solver work.** Add sensor-to-body transforms, reset and calibration fixtures, then compare constrained pose estimates against synchronized references. Measure still-angle error, turn delay, yaw return error and planted-foot displacement independently. Test false locking during steps. Keep stock driver and firmware through initial comparisons.
