# Stillness heartbeat: telling a still tracker from a dead one

**Status: simulation only, 23 December 2026, branches `panda/stillness` and `panda/stillness-live` (section 7: the liveness rule is in production code, off by default).** Nothing here was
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

Version 2 of the tail adds a sender sample time (and a similar tail exists for type-17
rotations). `stillness::parse` reads a version-2 tail as `Plain`, so nothing here changes;
`timestamp::parse_heartbeat` reads it. See docs/timestamp.md.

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

### Change in `src/tracking.rs` (made, section 7)

`Liveness` (an option on `Board`, default `None` = off) adds `still_until` and `proof_us`
to `Sensor`. The `liveness` and `contiguous` rules below run in production; sections 4 and
5 were measured with the earlier wrapper. `quiet-N` still needs the type-0 tail parsed in
the server loop with `stillness::parse` and keeps the wrapper in `src/sim/still.rs`.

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

## 7. Liveness rule in production (`src/tracking.rs`)

Option: `Board::liveness: Option<Liveness>`, default `None`. With `None` no line of the
old behaviour changes (all earlier tests pass unchanged). Fields: `cadence_us` (the
server's poll period), `k`, `margin_us` (hold = `k * cadence + margin`, 130 ms at
100 ms / k = 1 / 30 ms), `cap_us` (longest hold one proof can give, 500 ms),
`hole_tolerance` (largest sequence gap accepted between rotation and proof; 0 releases on
any hole, `u64::MAX` ignores holes), `max_still_us` (optional hard limit counted from the
last rotation). `Liveness::RECOMMENDED` is 100 ms, k = 1, 30 ms, cap 500 ms, tolerance 0,
no `max_still_us`.

Behaviour, per accepted datagram:

- A type 0, 12 or 19 datagram holds every sensor of the board that has a rotation and a
  normal status, until `arrival + hold`. Not extended by a late, duplicate or ping datagram.
- While held, and past the 100 ms expiry, the sensor is `live` at its last quaternion, with
  `hz` 0 (no extrapolation), `age_us` = age of the newest proof, and confidence falling
  linearly from 1 to 0 over the hold.
- Release at once: any rotation of that sensor; a handshake; a sensor status change; a
  sequence hole larger than `hole_tolerance` (proofs then do not count until the next
  rotation); a lapse of proofs (no proof within the hold = missed reply).
- A rotation arriving after a gap inside a valid hold does not start stall recovery (a
  50 ms gap is normally a network stall; here the board was proven alive). Without this the
  first rotations after stillness were `recovering` for about 12 ms.

Cap semantics: `cap_us` bounds what one proof gives, so the ghost window after a real
disconnect is at most the hold, however long the sensor was still. A literal limit "never
held more than 500 ms past the last rotation" is `max_still_us = Some(500_000)`: it works
as a limit but removes still support after half a second (row `max500` below: 0%
availability in a window that starts 1 s after the freeze), so it is off by default. A
dead IMU on a live board is held until its type 15 status change (about 2 s) unless it is set.

`src/sim/still.rs` now only sets `Board::liveness` for `liveness`, `contiguous` and the new
`tolerant-N` modes and passes datagrams through unchanged. The synthetic 100 Hz refresh
and the renumbering are gone for those modes.

### Results (development split, 39 clips, seed 1, `--all --stillness`)

Ghost = mean (p95 / max) ms from the start of the `dead` window to withdrawal, `dead`
clean. Hold 130 ms unless `hold2` (230 ms). All configs poll at 100 ms.

| Config | Still clean | Still lossy | Dead clean avail | Ghost ms mean (p95 / max) | Dead lossy ghost mean (p95 / max) |
|---|---:|---:|---:|---|---|
| earlier wrapper `liveness-poll-100` | 100% | 87.3% | 8.4% | 168 (222 / 222) | 119 (222 / 226) |
| `liveness-poll-100` (production) | 100% | 70.5% | 3.9% | **78** (132 / 132) | 54 (130 / 136) |
| `liveness-hold2-poll-100` | 100% | **90.3%** | 8.9% | 178 (232 / 232) | 137 (230 / 236) |
| `contiguous-poll-100` (tolerance 0) | 100% | 2.2% | 3.9% | 78 (132 / 132) | 4 (62 / 104) |
| `tolerant1-poll-100` | 100% | 43.6% | 3.9% | 78 (132 / 132) | 42 (130 / 136) |
| `tolerant2-poll-100` | 100% | 52.1% | 3.9% | 78 (132 / 132) | 44 (130 / 136) |
| `tolerant4-poll-100` | 100% | 59.0% | 3.9% | 78 (132 / 132) | 44 (130 / 136) |
| `tolerant2-hold2-poll-100` | 100% | 67.0% | 8.9% | 178 (232 / 232) | 113 (230 / 236) |
| `liveness-poll-100-max500` | 0% | 0% | 0% | none | none |
| `current` | 0% | 0% | 0% | none | none |

Reading it:

1. Clean still availability reproduces: 100%. The ghost window falls from 168 to 78 ms
   (90 ms; the old wrapper paid the 100 ms production expiry after each hold lapsed, so its
   effective hold was about 230 ms).
2. The old lossy figure (87.3%) reproduces only at the same effective hold: `hold2`
   (230 ms) gives 90.3% with a 178 ms ghost (old: 168). At the strict 130 ms hold, one lost
   or late proof ends the hold and lossy availability
   is 70.5%. The choice is a direct trade: each extra 100 ms of hold buys about 20 points
   of lossy availability and costs 100 ms of ghost.
3. The ghost window is bounded by the hold in every config and both networks: the maximum
   observed is hold + 2 ms (132 and 232 ms; lossy 136 and 236); held-out clips: max 132 and 232 ms on both networks
   (`target/still/prod.json`, not committed). It does not grow with how long the wearer was still.
4. Burst-aware tuning (`hole_tolerance`): releasing on any hole (`contiguous`) collapses
   lossy availability to 2.2%. Tolerating a gap of 1, 2 or 4 datagrams gives 43.6%, 52.1%
   and 59.0% at the same 78 ms ghost. Cost: a tolerated gap may hide a lost rotation, so the
   held pose can lag the truth by up to that many samples (about 10 ms of motion each). A
   burst longer than the tolerance still releases. Loss bursts that swallow a rotation and
   its proof are not detected by this rule; they are bounded by the hold only.
5. `normal` runs (no fault): availability 100.0% clean and 95.2 to 95.6% lossy against 99.9%
   and 94.7% for `current`: no loss from the option.
6. Traffic: unchanged from section 5 (422 B/s up, 400 B/s down per tracker at 100 ms).

Not measured: the effect on a real board, the solver's behaviour when it starts from a held
sample (the study starts suppression after calibration), and any battery cost.

### Rollback

Leave `Board::liveness` at `None` (the default; nothing sets it yet), or revert the commit
that adds `Liveness`. The old behaviour is the same code path with the option off.

### Turning it on

Needs the server edit in `docs/server.md` (poll every 100 ms and set the option). Suggested
start: `Liveness { k: 2, hole_tolerance: 2, ..Liveness::RECOMMENDED }` on a good link
(hold 230 ms), `RECOMMENDED` where a 130 ms ghost window matters more than lossy availability.