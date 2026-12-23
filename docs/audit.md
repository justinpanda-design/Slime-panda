# Phase 0: compatibility and implementation review

Scope: source inspection of tracker-to-pose paths, calibration, integration and reuse. No physical session, firmware build, installed binary comparison, full dependency audit or verification of every GUI path. Revisions below identify what was reviewed; `upstream/` contains local, ignored reference checkouts. Use `git -C upstream/firmware show v0.7.4:src/debug.h` to inspect a release file.

| Repository | Commit reviewed | Relevance |
|---|---|---|
| [Server v21.1.0](https://github.com/SlimeVR/SlimeVR-Server/tree/v21.1.0) | `c11dc54ed1a745ffc4b15db7f820d8d0c1993990` | Matches version in December log. Main `83941fd38e91cc91ca6b360deab5c2ae986dd1b6` differs only in workflows, ignore and localization configuration. |
| [Tracker ESP v0.7.4](https://github.com/SlimeVR/SlimeVR-Tracker-ESP/tree/v0.7.4) | `ba17ec607b6410753d024a496eedf90d27260ca2` | Protocol 23. Checked `src/network` and `SensorManager.cpp` against `9fae27ac71e0f8236a72f890da213f7dbf3f6908`; no changes there. |
| [Rust](https://github.com/SlimeVR/SlimeVR-Rust/tree/6d25f871f9fb4b2f52e2913ce35a2c771385a6a9) | `6d25f871f9fb4b2f52e2913ce35a2c771385a6a9` | Solver research, overlay, embedded targets, SolarXR client |
| [OpenVR Driver](https://github.com/SlimeVR/SlimeVR-OpenVR-Driver/tree/dcc0f56bcb2a3196d6f92b1ed1d029faa425b931) | `dcc0f56bcb2a3196d6f92b1ed1d029faa425b931` | Driver interface reference; installed revision unknown |

## Hardware evidence and risks

The December 13 server log identifies six v1.2 boards on firmware 0.7.4, each advertising sensor 0 as ICM45686, rotation data, protocol 23. Configuration includes hips, chest, upper and lower legs and feet; assignments alone cannot establish eight connected sensors or their current placements. Check sensor IDs during motion. The filter is `none`, drift compensation disabled, Stay Aligned enabled. Keep those unchanged for baseline tests. No serial numbers, MACs, network addresses or body measurements are needed here.

SteamVR bridge protocol 2 matched. Startup reported an existing driver in SteamVR's drivers folder, so check its actual version before bridge work. The six end-of-session timeouts occurred after pipe closure. Those events alone cannot diagnose intermittent in-session freezes.

`platformio.ini` targets ESP8266 / esp12e for BOARD_SLIMEVR_V1_2 (22). `src/boards/boards_default.h` describes primary SPI and optional secondary I²C. `src/sensors/SensorBuilder.h` selects SoftFusion for ICM45686. The upstream Rust firmware README lists ESP32-C3 and nRF52840. Neither establishes ESP8266 compatibility. Keep stock firmware; defer any embedded work until flash recovery, Wi-Fi stack, memory and driver support are demonstrated separately. Standard rotation frames lack raw gyro history and sensor sample timestamps. Host filtering cannot replace fusion from raw measurements or measure absolute one-way delay.

## UDP and firmware

- `src/sensors/sensor.cpp`, `SensorManager.cpp`, `debug.h`: release defaults suppress tiny changes (`OPTIMIZE_UPDATES`) and group ready sensors, with a 10,000 µs buffering threshold when some are pending. Actual build overrides are unknown. A quiet rotation stream while stationary is weak evidence of loss. Repeat under continuous motion and compare against all datagrams.
- `src/network/connection.cpp`, `packets.h`: big-endian u32 type, u64 sequence per outer datagram. Type 3 includes board, IMU, MCU, three reserved words, protocol, length-prefixed firmware and MAC. The 64-byte response starts with byte 3 and `Hey OVR =D 5`. Type 15 acknowledgement is u32 type plus sensor and status. Type 22 response advertises supported bundle formats. Server heartbeat is 1; tracker heartbeat 0. Signal type 19 carries an ID and signed RSSI (`wifihandler.cpp`, about every two seconds).
- Server paths below are under `server/core/src/main/java/dev/slimevr`. `tracking/trackers/udp/{UDPProtocolParser,UDPPacket,FeatureFlags}.kt`: type 100 uses u16 length including u32 inner ID, 101 uses u8 length including u8 ID; inner frames omit sequence. Type 17: sensor, subtype, four f32 XYZW, calibration byte; only subtype 1 is normal. Type 23: sensor, four Q15 rotation values, three Q7 acceleration values. v0.7.4 declares 100 and 17; compact support comes from the server spec. This recorder extracts rotations only.
- `UDPDevice.isNextPacket()` accepts sequence zero or values above the previous maximum. Its ten-second rejected-arrival count cannot directly count never-received datagrams. `TrackersUDPServer.kt` updates liveness and uses a one-second timeout; applies `AXES_OFFSET` before tracker rotation. The recorder uses device coordinates, counts forward sequence holes separately and starts a new epoch at a handshake. Late arrivals may fill a hole. Sequence gaps are evidence for investigation, never a direct Wi-Fi loss percentage.

## From orientation to SteamVR

| Source | Observation | Experiment or reuse decision |
|---|---|---|
| `filtering/QuaternionMovingAverage.kt` | Prediction folds rotation increments and interpolates with a capped, frame-time-scaled weight. Smoothing interpolates toward the target. | Compare noise reduction and phase delay at multiple rates. Limit prediction after gaps and test sudden stops. |
| `tracking/processor/skeleton/HumanSkeleton.kt`, `LegTweaks.kt`, `LegTweaksBuffer.kt` | Pose update includes Stay Aligned, transforms, leg correction. Floor clipping, skating and foot rotations have separate corrections and state. | Establish coordinate, mounting and reset parity first. Measure planted-foot displacement and false locks separately; clear state after resets. |
| `tracking/processor/stayaligned/{StayAligned,StayAlignedDefaults}.kt` | Rotates through trackers, scaling yaw adjustment by frame time, tracker count and IMU class. ICM45686 uses the good-IMU rate. | Compare repeated known facing poses with identical alignment settings. Separate yaw drift from body proportion errors. |
| `autobone/AutoBone.kt` | Uses recorded poses, adjustable skeleton offsets and target headset height. | Later record synchronized HMD/controller inputs; do not estimate dimensions from the phase 1 UDP file alone. |
| Rust `skeletal_model/rust/src/skeleton/solver.rs` | Graph solver has unfinished `todo!` branches. Overlay and SolarXR represent separate UI/client interfaces. | Evaluate graph conventions and constraints against fixtures before adopting; keep UDP separate. |
| Driver `src/VRDriver.cpp`, `TrackerDevice.cpp` | Pose request thread reads raw OpenVR poses, exchanges protobuf messages, and tracker devices publish `TrackedDevicePoseUpdated`. | Preserve existing driver initially. Validate protocol negotiation, units, handedness, tracker roles, disconnects and pose timing before live output. |

## Licensing

All four checkouts include LICENSE-MIT and LICENSE-APACHE. Server and Rust documentation describe dual licensing with exceptions; firmware and driver include dual contribution terms. This standalone code implements observed wire behavior independently. No upstream checkout is included in the Git index. Before copying or shipping upstream code, check individual files, submodules and assets, retain original unmodified notices and applicable license texts, document modifications and include required attribution. Review Cargo dependency licenses, OpenVR SDK terms, branding and project license before distribution. No public release or permission to use upstream branding is assumed.
