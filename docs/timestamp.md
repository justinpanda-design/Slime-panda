# Sender sample time

Software only. The wire format and its parser are in `crates/panda-protocol/src/timestamp.rs`.
The study is in `src/connectivity/` (`timing.rs`, `sim.rs`). The firmware change is a patch
description only: docs/firmware/timestamp.md.

## 1. Why

The server stamps a datagram with its arrival time. That hides three things:

- A stall in the access point releases old samples back to back. The board cannot tell a
  150 ms old sample from a fresh one, so it shows it `live`. docs/connectivity.md measured
  0.014% of `live` ticks in `hostile`.
- Arrival-interval jitter (`Pose::jitter_us`) mixes network variation with the sender's own
  send spacing.
- A stale datagram that is accepted (sequence reset) looks like a fresh sample.

A sender sample time fixes all three, with no clock synchronisation.

## 2. Wire format (both optional, both ignored by every existing reader)

`sample_us` is the low 32 bits of the board's monotonic microsecond counter, big endian.
It wraps every 71.6 minutes; only differences count (`timestamp::delta_us`, valid within
+-35 minutes). It is the time the sample was taken (IMU read), not the time of sending.

```text
type 0, stillness v2   header(12) | 0x53 | 2 | n | sample_us u32 | n x ( sensor u8 | quiet_ms u16 )
type 17 rotation       rotation(31) | 0x54 'T' | 1 | sample_us u32            (6 bytes)
```

- Stillness v2 is the v1 tail with version 2 and four more bytes. With `n = 0` it is a
  heartbeat that only carries the time, which version 1 cannot express.
- The rotation tail is for an outer type-17 datagram only. A rotation inside a bundle
  (types 100 and 101) has a length-prefixed entry; a tail there would change the entry,
  so bundles carry no stamp (shortcut: stamp only the datagram kinds the 0.7.4 firmware
  sends unbundled; revisit if bundles become common).
- Cost: 6 bytes per rotation (31 to 37 payload bytes), 4 per stillness heartbeat.

Compatibility, each covered by a unit test and the fuzzer:

| reader | sees |
|---|---|
| `decode` | the same `Packet` with or without either tail |
| `stillness::parse` | a version-2 tail is `Plain { seq }`, as any unknown version |
| SlimeVR server v21.1.0 | reads fixed fields of type 17 and does not read a type-0 payload (as for the v1 tail, docs/stillness.md) |
| `timestamp::parse_heartbeat` | `Some` only for a version-2 tail; `Err` when its length does not match its count |
| `timestamp::rotation_sample_us` | `Some` for the exact 6-byte tail; `None` for no tail or another magic or version; `Err` for a version-1 tail of the wrong length |

Fuzzing (`crates/panda-protocol/tests/fuzz.rs`): three seeds were added (timed heartbeat
with a sensor, timed heartbeat without, timed rotation), both parsers run on every case with
the allocation bound, a parsed timed heartbeat must also decode as plain type 0 with the same
sequence, read as `Plain` by the old parser and re-encode equal, a parsed rotation stamp must
leave `decode` unchanged, and the run must reach at least 1 in 500 cases for each kind.
`timestamp_tails_round_trip` covers 0 to 16 sensors, clamping and every truncation.

## 3. What the server measures (`src/connectivity/timing.rs`)

Per board, from accepted rotations only, with the offset between the two clocks unknown:

1. **Transit jitter**, RFC 3550 section 6.4.1: `D = (a_i - a_j) - (s_i - s_j)`,
   `J += (|D| - J) / 16`. The unknown offset cancels. It is network variation alone;
   `Pose::jitter_us` (arrival intervals) also contains the sender's spacing.
2. **Sample age**: `transit = a - s` relative to the first sample, minus its running
   minimum. The minimum may rise by 2.5% of the elapsed time (`DRIFT`), so a slow sender
   clock (the study uses +-2%) and a route change are followed. A silence of 500 ms lets
   the minimum rise about 12 ms, so a stall's age reads up to 2.5% of its length low.
   Real crystals drift 50 ppm, so `DRIFT` could be 100 times smaller in production
   (shortcut: 2.5% matches the study's skew).
3. **Stale-as-live elimination**: a `live` pose is withheld when
   `(now - arrival of its newest sample) + estimated age > 150 ms`. A sample that waited
   in a stall, or a stale datagram accepted after a sequence reset, then no longer counts as
   live. Counters: `withheld_ticks`, `false_withheld_ticks` (withheld although the sample
   was in fact under 150 ms), `old_live_aware_ticks` against the board's `old_live_ticks`.
4. A stamp that disagrees with the arrival clock by more than 5 s starts a new clock (a
   reboot the handshake did not announce, or a straggler from the old epoch). A handshake
   also starts one.

Virtual channel: each board keeps a 32-bit counter that advances one send period per
datagram (so the sender skew makes it drift against server time), restarts at 0 on reboot,
and starts 60 s before the wrap on odd boards. The stamp goes through
`append_rotation_tail` and `rotation_sample_us`, as it would on the wire.

```powershell
.\dev.cmd test --release --offline --locked --bin SlimePanda connectivity::tests::report_timestamps -- --ignored --nocapture
```

## 4. Results

**Not measured on this PC.** Windows Smart App Control blocked every newly built test
executable (os error 4551), and it was not bypassed. The table below is therefore empty;
`report_timestamps` prints it (6, 32 and 64 boards, all profiles) and GitHub CI will run
the unit tests. The assertions that exist are a clean-channel check (age error under
5 ms, transit jitter under 3 ms, nothing withheld, across the 32-bit wrap) and a
regression guard (aware old-live no higher than the board's, false withholding at most 1%
of `live` ticks). Neither threshold is derived from a measurement.

```text
(run report_timestamps and paste here)
```

What the design predicts, to check against that table: `clean`, `busy` and `reorder+dup`
show age errors under a few ms; `buffer-bloat` and `hostile` withhold the stall-released
samples that `oldLive%` counts; `clock-skew` shows no age error beyond the drift allowance.

## 5. Limits and risks

- The estimate is one-sided: delay present on every sample (a permanently congested link)
  is invisible, because only the minimum is known.
- Heavy-tail delay on a single sample is detected; delay on all samples of a board after a
  route change is absorbed at 2.5% per second.
- A sender that stamps at send time instead of sample time hides the time spent in its own
  queue. The firmware patch specifies the sample time.
- Not wired into `tracking::Board` or the server. Doing so adds a `sample_us` field to
  `Packet` and a decision about the 150 ms limit; that is a separate change.

## Measured: what a sender timestamp adds

GitHub Actions run [Study #3](https://github.com/justinpanda-design/Slime-panda/actions/runs/51506180989), branch `study/run-1`, Windows x64 release, seed 1. Raw output: `study-results` branch, `results/study/run-1/3/`.

With the proposed firmware sample time, the server can measure true network jitter (RFC 3550 transit jitter p50 171-2,756 us depending on the channel) and each sample's real age (error p50 0.3-1.0 ms, p99 up to 14 ms under buffer bloat). In the hostile profile, stale samples shown as live drop from 0.015% to 0.001% of ticks at 6 boards and from 0.014% to 0.000% at 32 boards, with 0.000% falsely withheld. This needs the firmware change in `docs/firmware/timestamp.md`; nothing changes for current trackers.
