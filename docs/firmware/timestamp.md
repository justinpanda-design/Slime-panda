# Firmware patch description: sender sample time

Description only. `upstream/` is not modified, built or flashed by this repository. The
target is SlimeVR firmware 0.7.4 (`upstream/firmware/src/network/connection.cpp`, read
only). Wire format and rationale: docs/timestamp.md. Prerequisite for the stillness part:
the stillness heartbeat of docs/stillness.md.

## What changes on the wire

| datagram | change | bytes |
|---|---|---|
| type 17 rotation (unbundled) | append `0x54 0x01 sample_us(u32 BE)` | +6 |
| stillness heartbeat (type 0) | tail version 2: `0x53 0x02 n sample_us(u32 BE) n x (sensor, quiet_ms)` | +4 vs version 1 |
| plain type-0 reply to a server heartbeat | unchanged, or the version-2 tail with `n = 0` | 0 or +7 |
| everything else, bundles (100, 101) | unchanged | 0 |

`sample_us` is `(uint32_t)micros()` taken when the IMU sample is read, not when the packet
is written. On ESP32 `micros()` is monotonic, restarts at boot and wraps every 71.6 minutes;
the server only uses differences, so no handling of the wrap is needed on the board.

## Patch outline

1. `Sensor` (the code that calls `sendRotationData`): record `m_SampleUs = micros()` where
   the fused quaternion is read, and pass it down. Add an optional parameter:
   `sendRotationData(sensorId, quaternion, dataType, accuracyInfo, uint32_t sampleUs = 0)`.
   The default keeps every existing caller compiling.
2. `Connection::sendRotationData`: after the `RotationDataPacket` is written by
   `sendPacket(SendPacketType::RotationData, ...)`, and only when the connection is not
   building a bundle (`!m_IsBundle`), write the six tail bytes before `endPacket()`. The
   packet is then 37 bytes instead of 31. A bundle must be left alone: its inner entries
   are length-prefixed, and a tail would change the entry length.
3. Stillness heartbeat: write `0x53 0x02 n sample_us` where version 1 writes `0x53 0x01 n`,
   with `sample_us = micros()` at the moment of sending. `quiet_ms` is unchanged.
4. Gate everything behind a build flag, `SLIMEPANDA_SAMPLE_TIME` (default off), so the
   stock firmware is bit for bit unchanged when it is not set. The official server v21.1.0
   ignores the extra bytes, but the flag keeps the choice with the person who flashes.
5. Do not use `micros()` of the send time for rotations that were queued: queued samples
   keep the time they were read. Otherwise a sample that waited in the board's own queue
   looks young to the server.

## Checks before it is merged upstream

- A 37-byte rotation is accepted by the official server v21.1.0 (it reads the fixed fields;
  this must be confirmed on the real server, it is not tested here).
- MTU: 37 bytes of payload is far below the Wi-Fi frame size. Airtime grows 6 bytes per
  datagram, about 0.5 kB/s per sensor at 100 Hz.
- Power: one `micros()` read per rotation, no measurable cost; the larger frame adds a few
  microseconds of radio time per datagram. Not measured.
- Sensors with different read times on one board: stamp each rotation with its own read
  time, not one per board cycle.
- Rollback: build without the flag; the server treats a datagram without a tail as before.

## What was verified in this repository

`crates/panda-protocol` encodes and parses both tails, `decode` and `stillness::parse` return
the same results with and without them, and the fuzzer covers both parsers
(docs/timestamp.md, section 2). Nothing in `upstream/` was compiled or run.
