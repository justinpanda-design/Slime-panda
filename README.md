# Slime Panda — Rust tracking engine 0.3.5

**Continuing in Codex:** [Start prompt](CODEX_START.md) · [Engineering handoff](CODEX_HANDOFF.md) · [Offline verification runbook](docs/codex-runbook.md)

Independent Windows prototype. Receives SlimeVR tracker data, solves an 18-joint skeleton, publishes orientations and joint positions, and records and replays motion. The SteamVR bridge currently runs against a simulated peer only. This program does not write tracker settings or flash firmware.

- [Upstream audit and hardware compatibility](docs/audit.md)
- [Architecture, measurements and next experiments](docs/validation.md)
- [Phase 2 server, protocol, testing and limits](docs/server.md)
- [Phase 3 calibration, skeletal solver and Motion Lab](docs/solver.md)
- [Development plan, review and evidence](docs/foundation.md)
- [Windows desktop replay](docs/desktop.md) · [Public IMU and optical validation](docs/imu-validation.md)
- [Registry migration and rollback](docs/registry.md) · [Motion Lab design](docs/design.md) · [SteamVR integration design](docs/steamvr.md)

**Upgrading from SlimeVR Next:** Build `SlimePanda.exe` and update any shortcuts or scripts. The existing checkout and private state directory retain their original names. Opening an unversioned registry creates a backup and migrates it in place. Old SVN1 recordings remain readable. New SVN2 recordings require this build or later.

## Test Wi-Fi trackers with the dashboard

Run `.\target\release\SlimePanda.exe dashboard` to open the local control
panel. Close SlimeVR Server first. On a trusted private LAN, confirm the
network and click **Start server**. Turn on configured trackers one at a
time and check the sensor rows. The dashboard refreshes once per second.

Click **Stop server** to assign body roles in the last readings table.
Assignments save to the same registry as the CLI. Select **Start with 3D**
and **Open 3D viewer** for [neutral calibration](docs/solver.md). Keep the
dashboard open while testing; refreshing or closing it requests a stop.
Two minutes without a dashboard connection also stops the server.
Use `dashboard --local-only --state target/panel-test` to test locally
with a separate registry. The dashboard cannot provision Wi-Fi or drive SteamVR.
Two experimental options sit under the Start button and lock while the server runs:
**Keep still trackers live** (`--stillness`) and **Refine leg calibration while
walking** (`--calibration axis-gated`; walk a few steps after the neutral pose).
Both are off by default and tested in simulation only.

## See the skeleton

The [Windows desktop prototype](docs/desktop.md) opens synthetic SVN3 sessions, including built-in six- and eight-board examples. It starts paused. The HTML viewer below works independently of the desktop build.

From this directory on Windows x64, build and generate a standalone demo (see [building](#building) for prerequisites):

```powershell
.\dev.cmd build --release --locked
.\target\release\SlimePanda.exe demo captures/demo.html
Start-Process captures/demo.html
```

The example shows synthetic marching and a squat. Drag to rotate, scroll to zoom, and scrub to inspect knee flexion. For a live session, first identify boards and assign sensor roles as described in [the solver guide](docs/solver.md).

## Check the driver protocol offline

For the six-role example, run `.\target\release\SlimePanda.exe stance-check` to measure [synthetic ankle and knee error](docs/solver.md#six-board-stance-check) during a squat and check recovery after one shin stops sending. Add `--stress` for alternating leg lifts, floor motion and [relative yaw experiments](docs/solver.md#relative-yaw-experiments). Stabilization and yaw alternatives only affect diagnostic comparisons. The bridge still withholds inferred foot rotations.

To see a [synthetic SVN3 session](docs/sessions.md) with timed head and hand poses, tracker faults, a calibration reset and mock driver output:

```powershell
.\target\release\SlimePanda.exe session-demo target/six.svr
.\target\release\SlimePanda.exe session-check target/six.svr --output target/six.html
```

Open the HTML locally. Use **Next return to ready** to inspect recovery by role. Add `--feet` to `session-demo` with a new filename for eight simulated boards.

Run `.\target\release\SlimePanda.exe soak-check --cycles 360` for [one simulated hour](docs/solver.md#offline-reliability-check) of sitting, crouching, stepping, packet faults and bridge recovery. Motion Lab replays with sensor faults include **Next input issue** to pause at each change.

`network-check --cycles 60 --seed 20261223` compares [nine packet schedules and four reversal controls](docs/network-validation.md). `cmu-check <file.bvh>` scores the knee model and [six-board motion replay with combined faults](docs/pose-validation.md#six-board-motion-replay) on a supported public motion capture clip. See also [six-board mounting tests](docs/mount-validation.md). [Motion Lab](docs/motion-lab.md) can pin a pose, inspect sensor history and jump between faults.

The [49-clip validation guide](docs/pose-validation.md#forecasting-on-additional-subjects) covers held-out subjects, prediction during abrupt stops and sensitivity to packet-gap timing. These experiments do not change live tracking.

```powershell
.\target\release\SlimePanda.exe bridge-check
.\target\release\SlimePanda.exe bridge-check --runs 100
.\target\release\SlimePanda.exe bridge-check --stress --runs 100
.\target\release\SlimePanda.exe bridge-check --pipes --stress
```

The first command checks two simulated driver sessions with the Rust solver. The second also times the complete scenario. `--stress` adds blocked writes, delayed activation, split input and abrupt disconnection. These commands run locally without opening SteamVR, creating devices or reading personal tracking data. See the [scenario and its limits](docs/steamvr.md#offline-check).

`--pipes` exchanges the same synthetic messages with a worker thread over private anonymous OS pipes. Write stalls are simulated. No network listener or SteamVR pipe is opened.

## Real-time server

Use a trusted private LAN with the official SlimeVR server closed. Start this first, then turn on the trackers. The terminal shows updates once per second. This is a standalone test outside VRChat. For a clean recording shutdown, let `--seconds` expire.

```powershell
.\target\release\SlimePanda.exe serve --seconds 120 --capture captures/first-live.svr
```

`serve` listens for discovery on IPv4 UDP port 6969. It keeps a private MAC-to-board mapping and role labels in `%LOCALAPPDATA%\SlimeVR-Next\devices.json`. Keep that file private. Reopen the official server after the run. For offline use, skip this step entirely.

## Offline demo

From PowerShell in this directory:

```powershell
$app = ".\target\release\SlimePanda.exe"
& $app replay captures/clean.svr
& $app compare captures/clean.svr captures/stall.svr
& $app evaluate captures/stall.svr
& $app bench captures/clean.svr --runs 100
```

To regenerate the examples on a fresh checkout, build first, then run:

```powershell
& $app simulate captures/clean.svr --seconds 60
& $app simulate captures/stall.svr --seconds 60 --stall-ms 200
& $app simulate captures/loss.svr --seconds 60 --drop-every 20 --noise-deg 2
```

Files are created exclusively. Choose new filenames for additional runs. `play` streams JSON lines using the original interarrival schedule starting at the first packet. Windows scheduling and stdout backpressure may delay playback. Use `replay` for deterministic calculations independent of wall time and `evaluate` for the server's freshness rules. `compare` returns both full reports and candidate minus baseline differences; use matched board assignments, motion and duration. Board numbers are session-local with `record` and persistent with `serve`.

[Streaming replay](docs/validation.md#streaming-replay) reads completed SVN1 and SVN2 files incrementally. `solve` and `play` validate the whole recording before output. `replay` and `compare` keep intervals for exact percentiles. `bench` still loads the capture into memory.

## Live recording

For the [two-minute baseline](docs/validation.md#six-board-baseline), follow the timed sequence below: 20 seconds warmup, 20 still, 40 turning, 20 stepping and 20 still in the original pose. `baseline` reads an existing recording locally and prints JSON.

`record` temporarily acts as the tracker endpoint. It sends handshake, sensor acknowledgement, bundle capability and keepalive replies. Use it only on a trusted private LAN, outside a VR session. Close the official SlimeVR server first and leave SteamVR off. Start recording before turning on the trackers:

```powershell
$file = "captures/session-$(Get-Date -Format yyyyMMdd-HHmmss).svr"
& $app record $file --seconds 120
& $app baseline $file
& $app replay $file
```

Default bind is `0.0.0.0:6969` for IPv4 discovery broadcasts. `--bind 127.0.0.1:6969` restricts it to software trackers on this PC. Windows may prompt for network access. No firewall changes are automatic. The console reports board connections and five-second totals. No rotations causes an error. Once recording ends, reopen SlimeVR and let trackers reconnect. Restart the trackers if needed. The recorder never launches or closes other programs.

Keep recordings private. The file contains motion but excludes addresses, hardware identifiers, raw handshake payloads and credentials. `captures/`, `.svr`, build products and upstream references are ignored by Git.

## Building

Tested on x64 Windows with stable Rust 1.100.1 MSVC and Visual Studio C++ tools. On a standard installation with a Windows SDK use `cargo` directly. On this PC `dev.cmd` supplies the Microsoft.Windows.SDK.CPP.x64 10.0.26100.9457 import libraries extracted under `upstream/c` for the command's lifetime. The official NuGet package is local only. Keep the lockfile: this environment blocked a build helper from a newer JSON dependency.

```powershell
.\dev.cmd build --release --locked
.\dev.cmd test --workspace --release --locked
.\dev.cmd clippy --workspace --release --locked --all-targets -- -D warnings
.\dev.cmd fmt --all --check
```

All server, filtering, skeletal math and automated tests are Rust. Motion Lab uses a browser canvas and JavaScript for display and playback. The `.cmd` helper only locates build tools. `tools/Reference.java` and `tools/BridgeReference.java` are optional offline comparison harnesses using the installed SlimeVR JAR. The Rust server does not use Java. No remote or license for distribution has been configured.

Experimental options for `serve` (off by default, simulated evidence only): `--stillness`, `--calibration axis-gated` and `--still-bias`. See [docs/server.md](docs/server.md#experimental-server-options-24-december-2026).
