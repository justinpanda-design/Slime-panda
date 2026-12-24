# Protocol fuzzing and Wi-Fi connectivity model

Software only. No sockets, trackers or network. Both parts are deterministic and seeded.

## 1. Protocol fuzzer

`crates/panda-protocol/tests/fuzz.rs`, std only (a counting global allocator and a
splitmix64 generator inside the test).

```powershell
.\dev.cmd test -p panda-protocol --release --offline --locked --test fuzz
$env:PANDA_FUZZ_SEED = 7   # other seeds; default 20261223
```

- Seeds: a valid datagram of every type (0 plain and with stillness tail, 3, 10, 12,
  15, 17, 19, 22, 23, an unknown type, bundles 100 and 101 with five inner kinds each
  and empty bundles).
- Mutations (1 to 4 per case): bit flip, truncation, insert/delete byte, interesting byte
  values, splice from another seed, type rewrite (boundary and random u32), length and
  count field overwrite (0, 1, 3, 255, 256, 0x7fff, 0xffff), sequence extremes, 0xff/0x00
  runs, and huge tails (up to 70 000 bytes of random data or repeated tiny bundle entries).
- Per case: `decode`, `stillness::parse` and `identity` must not panic. Allocation per
  call is at most 64 bytes per input byte plus 4 KiB (largest single allocation 32 per
  byte plus 1 KiB), so no length field drives an allocation. Accepted rotations are unit
  quaternions. A parsed heartbeat must also decode with the same sequence and a
  re-encode must parse equal.
- Round trip: every valid seed decodes to the expected rotations and RSSI, every strict
  truncation returns without panic, and the stillness tail round-trips for 0 to 16
  sensors.
- Size: 3 million cases per run in release (1.2 s), 150 000 in debug (overflow checks on).

Result: 40 extra seeds (120 million cases) plus debug runs found **no panic, no
overflow and no unbounded allocation** in `crates/panda-protocol`, so no source change
was needed there. One observation, not a bug: a stillness tail `S, 1, 0` (zero entries)
parses as `Still { sensors: [] }`, while `encode` writes an empty sensor list as a plain
12-byte heartbeat. Both are accepted and equivalent for consumers.

## 2. Connectivity model

`src/connectivity/` (test-only, `#![cfg(test)]`). Boards send 100 Hz type-17 rotations
over a seeded link into the production `tracking::Board`, ticked every 2 ms
(`snapshot_at`) with the arrival time as board clock, as `server.rs` does.

```powershell
.\dev.cmd test --release --offline --locked --bin SlimePanda connectivity::
.\dev.cmd test --release --offline --locked --bin SlimePanda connectivity::tests::report_profiles -- --ignored --nocapture
```

Channel per board: Gilbert-Elliott burst loss, log-normal jitter plus a Pareto heavy
tail (5 ms minimum, 1.5 s cap), reorder (extra delay), duplication, buffer bloat
(a stall holds every packet and releases them together, 100 us apart), roaming blackouts,
sender rate skew with random walk, board reboots (down 0.5 to 3 s, handshake retried
every 500 ms, sequence restarts at 0). 300 virtual seconds, seed 20261223.

Truth stays outside the board. A datagram is *genuine* when it starts a newer reboot
epoch or exceeds every accepted sequence of its epoch.

| column | meaning |
|---|---|
| loss% | sent datagrams not delivered (loss and blackouts) |
| stale-det | last genuine arrival to the first tick the pose leaves `live` (p50/p99 ms, count) |
| off-det | last genuine arrival to the first tick `online` is false, silences of 1 s or more |
| falseDisc | events/ticks with `online=false` although a genuine datagram arrived within 1 s |
| badRej | genuine datagrams the board refused (lockout) |
| badAcc | non-genuine datagrams the board accepted (duplicate, late or old-epoch: stale acceptance) |
| oldLive% | `live` ticks whose sample left the tracker over 150 ms earlier |
| recov | first genuine arrival after a 300 ms gap to the first `live` tick with confidence above 0 (p50/p99/max ms, count) |
| unrec | recoveries not finished before the next gap or the end of the run |
| ns/bt | wall-clock ns per board per tick for `snapshot_at` (not ingest), release build, this PC |

```text
profile       boards  loss%  rebt | stale-det p50/p99  n | off-det p50/p99 n | falseDisc | badRej badAcc | oldLive% | recov p50/p99/max  n unrec | ns/bt
clean            32   0.00     0 |   -/-         0 |   -/-       0 |   0/0   |  0    0 | 0.000 |  -/-/-        0   0 | 16
busy-2.4GHz      32   3.79     0 |   -/-         0 |   -/-       0 |   0/0   |  0    0 | 0.000 |  -/-/-        0   0 | 16
buffer-bloat     32   0.75     0 | 101/102    1058 |   -/-       0 |   0/0   |  0    0 | 0.000 | 12/21/28   1057   1 | 16
reorder+dup      32   0.70     0 |   -/-         0 |   -/-       0 |   0/0   |  0    2 | 0.000 |  -/-/-        0   0 | 16
clock-skew       32   0.40     0 |   -/-         0 |   -/-       0 |   0/0   |  0    0 | 0.000 |  -/-/-        0   0 | 16
roaming          32   4.85     0 | 101/102     285 | 1001/1002 197 |   0/0   |  0    0 | 0.000 | 11/16/22    285   0 | 16
reboots          32   1.66   434 | 101/102     432 | 1001/1002 351 |   0/0   |  0    0 | 0.000 |  8/18/25    432   0 | 16
hostile          32  12.56   313 | 101/102     856 | 1001/1002 385 |   4/24  |  5  216 | 0.014 | 12/145/293  846  16 | 16
hostile           6  11.86    47 | 101/102     155 | 1001/1002  57 |   1/6   |  1    1 | 0.015 | 12/52/215   154   2 | 18
hostile          64  12.57   661 | 101/102    1723 | 1001/1002 799 |   5/29  |  7  310 | 0.011 | 12/105/293 1708  32 | 17
```

`rebt` is the number of reboots. Profiles are in `src/connectivity/channel.rs`;
`hostile` combines every impairment. `busy-2.4GHz` (3.8% loss, 1.6 s tail delays,
bursts) and `buffer-bloat` (stalls of 0.1 to 0.6 s) produce no refused or wrongly
accepted datagram.

### What the numbers say about the current code

1. Detection is exactly the constants: `stale` at 100 ms (p50 101, p99 102 ms) and
   `offline` at 1 s (1001/1002 ms). The board adds nothing and is never early.
2. Recovery after a gap is 8 to 12 ms at p50 (the 3-tick recovery hold). The p99 of 145
   ms and max of 293 ms occur only in `hostile`, where heavy-tail delays keep a sensor in
   `recovering`/`catching_up`. Sixteen of 862 recoveries there (`unrec`) are cut short by the
   next gap.
3. **Lockouts are rare but real.** In `hostile`, 5 genuine datagrams were refused (7 at
   64 boards), causing 4 false disconnect events lasting 24 ticks (48 ms) in total. Cause:
   after a handshake, for 32 datagrams, a forward sequence jump over 64 is refused once
   (`PROBE_JUMP`). A burst that loses more than 0.64 s of datagrams right after a reboot
   triggers it. Without reboots there are 0.
4. **Stale acceptance** (216 of about 840 000 accepted in `hostile`) is confined to the
   same post-handshake window: a datagram more than 16 behind the high-water mark is taken
   as a new epoch, so a late datagram resets the mark backwards. Evidence: `hostile` with
   reboots disabled gives 1; without stalls 12; without reorder and duplication 16; without the
   heavy tail 142. It needs a reboot plus a burst or large reorder in the first 32
   datagrams. The same limit also bounds `reorder+dup` to 2 accepted duplicates.
5. A duplicate handshake is not the cause. Dropping handshakes that follow accepted data
   by under 100 ms changed 216 to 207, so that filter is not worth proposing.
6. `oldLive%` is 0.014 (hostile only): the board marks a pose `live` when a stall
   release delivers an old sample, because it cannot see sender age. 150 ms old samples
   were served as live for 1.4 in 10 000 ticks.
7. Cost: 16 to 18 ns per board per tick for the snapshot at 6, 32 and 64 boards, flat.
   Ingest was not timed per packet (the timer would cost more than the call).

### Proposed changes (not applied; this task changes no defaults)

| proposal | evidence | expected effect |
|---|---|---|
| Make the post-handshake probe window depend on time as well as count (for example only the first 500 ms) and require 2 consecutive datagrams before taking a far-behind sequence as a new epoch, as the forward jump already does | all 216 stale acceptances and 5 refusals sit in the 32-datagram window; none without reboots | removes most badAcc and badRej; cost is one extra datagram to resynchronise a true reboot that keeps old numbering |
| Raise `PROBE_JUMP` from 64 or scale it with elapsed time since the handshake | refusals follow a 0.64 s loss burst after a reboot | removes 5 refusals / 4 false disconnect events per 32 boards x 300 s |
| Add an optional sender timestamp to the stillness tail or use `quiet_ms` to bound sample age | `oldLive%` 0.014 in `hostile` | lets the server mark a stall-released sample as stale; needs firmware support |
| No change to `STALE` (100 ms) or `TIMEOUT` (1 s) | detection is exact and no profile produced a false disconnect from timing alone | none |

Not modelled: tracker clock timestamps (the board ignores them, so skew only changes the
send rate, which showed no effect at +/-2%), the server ping echo, multiple sensors per
board, and the real UDP receive path.
