# Stillness heartbeat: telling a still tracker from a dead one

**Status: simulation only, 23 December 2026, branch `panda/stillness`.** Nothing here was
built into firmware, flashed or run on a tracker. Network and IMU numbers are the
assumptions in `docs/simulation.md`.

## 1. What firmware 0.7.4 already sends

Read from `upstream/firmware` (`src/sensors/sensor.cpp`, `src/network/connection.cpp`,
`wifihandler.cpp`, `batterymonitor.cpp`, `debug.h`):

| Packet | When | Notes |
|---|---|---|
| Rotation (17) | Only if some quaternion component moved by 1e-4 or more since the last one sent (`OPTIMIZE_UPDATES`, `equalsWithEpsilon`). At most 100 Hz (SoftFusion `maxSendRateHz`). | A still tracker sends nothing. **There is no periodic rotation heartbeat.** The "150 ms heartbeat" assumed in `network-validation.md` is not in this source. |
| Heartbeat (type 0) | Only as a reply to a server type-1 heartbeat. | 12 bytes. Takes the next number of the board sequence. |
| Ping (10) | Echo of the server packet. | The echo carries the server's sequence, not the board's. `Board::ingest` ignores it. |
| Signal strength (19) | Every 2 s. | |
| Battery (12) | Every 10 s (`batterySampleRate`). | |
| Sensor info (15) | Only on status change. | A failed IMU shows up here. |

The Slime Panda server already sends a type-1 heartbeat and a ping to every board every
500 ms (`src/server.rs`). The type-0 reply is ingested and refreshes the 1 s board
liveness, but not the 100 ms per-sensor expiry. So today a still tracker falls out of
tracking 100 ms after its last rotation although the board is demonstrably alive.

All datagrams of a board share one sequence counter, so a type-0 reply with number
`last_rotation_seq + 1` proves that no rotation was sent in between.

## 2. Designs

| Name | Firmware change | Proof that a quiet sensor is still |
|---|---|---|
| `liveness-poll-N` | none | The server polls every N ms. Any type 0, 12 or 19 datagram accepted after the last rotation holds the sensor. |
| `contiguous-poll-N` | none | As above, but only if no sequence number is missing since the last rotation. |
| `*-rssi-2000` | none, no extra traffic | Same rules, with the existing 2 s signal-strength packet as the only proof. |
| `quiet-N` | yes, about 15 lines | Stillness heartbeat (below). |

### Packet layout (`crates/panda-protocol/src/stillness.rs`)

An optional tail on the type-0 datagram, after the 12-byte header:

```text
0x53 'S' | version = 1 | count n (<= 16) | n x ( sensor u8 | quiet_ms u16 big endian )
```

`quiet_ms` is the time since that sensor last sent a rotation, saturating at 65535.
Cost: 18 bytes of payload for one sensor, 46 bytes on the air with IPv4 and UDP headers.

Compatibility: `panda_protocol::decode` is unchanged and returns the same `Packet` with or
without the tail (unit test). The official server v21.1.0 does not read a type-0
payload (`UDPPacket0Heartbeat`, `TrackersUDPServer.kt`). A tail with another magic or
version is a plain heartbeat. A version-1 tail whose length does not match its count is an
error. Old firmware sends the plain 12-byte form, which `stillness::parse` returns as
`Plain`.

### Firmware behaviour (virtual firmware in `src/sim/firmware.rs`)

When the rotation is suppressed, send a stillness heartbeat in the first quiet slot (the
"stop marker", so a stop is announced within 10 ms) and then every N ms while quiet. Never
send one while rotations flow. Old firmware sends none; the server then falls back to the
current behaviour.

### Server rules (`src/sim/still.rs`)

A proof holds the sensor for `k * N + 30 ms` (k = 1 unless stated). While the hold is
valid the held quaternion is re-presented at 100 Hz, so the unmodified 100 ms expiry does
not fire. When the hold lapses the production expiry withdraws the sensor 100 ms later.
Any new rotation cancels the hold. `quiet-N` accepts a heartbeat only if
`quiet_ms + 10 ms >= (arrival - server's last rotation arrival)`: a rotation that was sent
and lost makes the tracker's quiet time shorter than the server's. Late and duplicate
datagrams are rejected by real sequence number before any of this.

### Change needed in `src/tracking.rs` (not made, owned by another bot)

Add `still_until: u64` to `Sensor`. On an accepted proof set it to `arrival + hold`. In
`fill_snapshot`, treat `elapsed >= STALE` as live while `now < still_until`, suppress
prediction (rate 0) and keep confidence from the proof age. That removes the extra 100 ms
the wrapper pays after a hold lapses, so the withdrawal times below would fall by about
100 ms. Expose `Packet`'s type-0 tail to `Board::ingest` (parse in the server loop with
`stillness::parse`).

## 3. Failure cases

- **Dead after still:** the last proof holds up to `k*N + 30 ms`, then 100 ms more in the
  wrapper. The pose is wrong by whatever the wearer does in that time.
- **Lost proof while still:** the hold lapses and the sensor drops until the next proof.
  `hold2` tolerates one loss and doubles the ghost window.
- **Loss burst while moving:** no proof is ever sent while rotations flow, so a burst
  gives the old 100 ms expiry. `liveness` can wrongly hold if a reply survives a burst
  that swallowed rotations; `contiguous` and `quiet` refuse.
- **Sequence hole during stillness** (`contiguous`): voids the proof until the next
  rotation. Under 3% loss this is the usual case (below).
- **Jitter** (`quiet`): reordering over 10 ms refuses legitimate proofs.
- **Dead IMU, live board:** not covered by a heartbeat. Firmware reports it with a type-15
  status change within about 2 s.
- **Calibration:** the 2 s neutral hold needs samples. With suppression the hold would send
  one packet. The study starts suppression at scoring (2.5 s). Real hold behaviour is unknown.

## 4. Method

`SlimePanda mocap-sim --all --stillness` (49 CMU clips, seed 1, deterministic, 153 s).
Suppression is on from the start of scoring. Each clip is run three ways, on the `clean`
(2 ms, lossless) and `lossy` (3% i.i.d., bursts, 30 ms reordering) networks:

- `still`: the wearer freezes at 30% of the clip for 1 to 1.5 s plus 2 s. Scored window: the last 2 s.
- `dead`: frozen for 1 to 1.5 s, then the wearer moves on and the left shin board loses its
  link for the 2 s window (both directions). Its wire is identical to `still` until the
  window. A published tick in this window is a ghost.
- `normal`: the clip unmodified.

The window offset (0 to 490 ms) is a per-clip hash, so windows do not align with the
proof grid. Only the IMU profile `clean` is used: the noise in `noisy` and `combined`
(0.15 degrees) defeats the 1e-4 suppression, so those profiles send every sample anyway.
Truth never reaches the server rules.

## 5. Results (development split, 39 clips; `target/still/all.json` has the held-out split too)

Availability is the share of window ticks published. `Ghost ms` is the mean time from the
start of the `dead` window to withdrawal (the current policy has no tracker to withdraw:
it expired long before). Ankle RMS in `still` is dominated by the body-model floor on
reverse-bend clips (about 25 mm even for the clean `normal` run), so compare it across rows
only; in `dead` it is the ghost error.

| Config | Still, clean avail | Still, lossy avail | Dead, clean: avail / ghost ms mean (p95) / ankle RMS mm | Dead, lossy: avail / ghost ms mean (p95) | Uplink / downlink B/s per tracker, still |
|---|---:|---:|---|---|---|
| current | 0.0% | 0.0% | 0.0% / none | 0.0% / none | 22 / 0 |
| liveness-poll-100 | 100% | 87.3% | 8.4% / 168 (222) / 82 | 7.8% / 119 (222) | 422 / 400 |
| contiguous-poll-100 | 100% | **2.6%** | 8.4% / 168 (222) / 82 | 4.7% / 9 (160) | 422 / 400 |
| liveness-rssi-2000 | 77.7% | 59.1% | 43.9% / 343 (1,842) / 135 | 37.8% / 149 (1,546) | 22 / 0 |
| contiguous-rssi-2000 | 77.7% | 45.6% | 43.9% / 343 (1,842) / 135 | 37.8% / 108 (870) | 22 / 0 |
| quiet-50 | 100% | 71.0% | 7.0% / 140 (162) / 78 | 5.7% / 86 (174) | 942 / 0 |
| quiet-100 | 100% | 56.6% | 8.3% / 166 (212) / 96 | 6.7% / 79 (216) | 482 / 0 |
| quiet-250 | 100% | 45.0% | 11.1% / 221 (352) / 81 | 9.0% / 95 (336) | 206 / 0 |
| quiet-500 | 100% | 42.1% | 19.1% / 381 (582) / 109 | 16.0% / 146 (566) | 114 / 0 |

`normal` (no fault): availability and ankle RMS match the current policy within 0.1 point
on every config (clean 99.9% to 100.0%, lossy 94.7% to 95.4%). Max ankle error is
unchanged at 1,011 mm (body-model floor). Uplink in `normal` is 6.5 kB/s per tracker, so
the heartbeat adds 0.2% at 100 ms.

Reading it:

1. **No firmware change gets the clean-network gain.** Polling at 100 ms makes a still
   tracker 100% available (from 0%), and the ghost window after a real disconnect is about
   170 ms. `quiet-N` has the same availability and a slightly shorter ghost window, but it
   needs firmware and sends from the tracker.
2. **Under loss nothing is good yet.** `contiguous` collapses to 2.6% because one lost
   datagram voids the proof. `quiet` refuses proofs when jitter exceeds the 10 ms tolerance
   and drops on one lost heartbeat. `liveness` keeps 87% but is the rule that cannot tell a
   swallowed burst from stillness. Tuning (larger tolerance, `hold2`, repeats) was not done.
3. **Cadence trades ghost against traffic**, as expected: 50 ms is 942 B/s up, 500 ms is 114
   B/s, with the ghost window growing from 140 to 381 ms on a clean network.
4. **RSSI-only (free) gives 78% still availability and ghost windows up to 1.8 s.**
5. Ghost ankle error while published is 78 to 135 mm RMS, up to 790 mm. The dead tracker
   is shown at its last pose while the wearer moves, so any hold needs the short window.

### Cost (estimates, not measured)

- Bandwidth: 46 bytes on the air per heartbeat (table above). Polling costs 40 bytes down
  and 40 up per period per tracker.
- Battery: no ESP8266 measurement exists. Each extra transmit is under a millisecond of
  radio time; at 100 ms that is about 10 transmits/s against 100 rotations/s while moving,
  and only while still. Polling also needs the receiver awake, which `quiet-N` does not. Treat
  both as unmeasured until a bench power trace exists.

## 6. Conclusion

Firmware does not have to change to stop treating a still tracker as dead on a good link:
use the server heartbeat that already exists, at 100 ms instead of 500 ms, and hold the sensor
while replies arrive (`liveness`). Whether firmware is needed on a bad link is **not
settled by this study**: the three rules all lose to the loss model for different reasons.
No firmware patch is included for that reason (the behaviour is 15 lines in
`Sensor::sendData`, described in section 2). Before any flash, owner presence is required
(`mission.md`).

Limits: one seed; single sensor per board; the dead board is always the left shin; IMU noise
disabled; hold not simulated for real firmware; the lossy net is an assumption; no
quantisation of `quiet_ms` jitter on the device; wrapper renumbers sequences so
`Board` hole statistics are zero in these runs.
