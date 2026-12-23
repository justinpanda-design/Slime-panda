# Slime Panda desktop replay

This optional Windows app opens the six-board synthetic example, paused.
Use **Eight boards** to add simulated foot sensors or **Open SVN3** for a
local [synthetic session](sessions.md). The existing packet recorders
and SVN1/SVN2 files have separate CLI workflows.

## Build

Use the [Rust prerequisites](../README.md#building), a Windows .NET SDK
with .NET 10 targeting packs, and the .NET 10 Windows Desktop Runtime.
No package feed, installer, browser component or administrator access is
needed. The project copies the release engine beside the client on build.

```powershell
.\dev.cmd build --release --locked
$env:DOTNET_CLI_TELEMETRY_OPTOUT = '1'
$env:DOTNET_GENERATE_ASPNET_CERTIFICATE = 'false'
dotnet restore desktop\SlimePanda.Desktop.csproj --configfile desktop\NuGet.Config
dotnet build desktop\SlimePanda.Desktop.csproj -c Release --no-restore
$app = '.\desktop\bin\Release\net10.0-windows\SlimePanda.Desktop.exe'
Start-Process $app
```

Keep the executable, companion files and `SlimePanda.exe` together.
The client is framework-dependent and unsigned. If Windows blocks a
build, leave application policy in place. The [standalone HTML export](sessions.md)
is a separate presentation option.

## Inspect a replay

- Press Ctrl+Space for play/pause, Ctrl+Left or Ctrl+Right to step, or
  use the slider. Select playback speed from 0.25× through 2×. Playback
  follows elapsed time; busy windows can skip displayed frames.
- Select a session change to jump to its first affected tick. **Next
  change** and **Next recovery** wrap at the end. Recovery includes a
  role returning to ready, head anchoring or hand IK reactivation. These
  transitions can also occur during initial acquisition.
- Compare input age and confidence with the solver status and knee angles.
  A dash means unavailable. Confidence represents receiver freshness.
  The mock driver counts cover the whole session, including invalidations.
- Three orthographic views follow the pelvis horizontally. The vertical
  axis uses solver height above the floor. Mint indicates anatomical left,
  lavender right. Joints include inferred locations. A blank grid indicates
  no solved pose. The fixed view can clip unusually high or wide poses.

## Process and data boundary

WPF provides Windows controls, keyboard navigation and drawing. Each load
starts a private Rust `desktop-replay` child by absolute path, with shell
execution disabled. The UI reads stdout on a worker, checks the version,
timestamps, frame count, final timestamp and exit status before enabling
playback. A load clears the previous pose. Closing the window cancels
only its own load. No listener, private registry, tracker connection,
live server control, SteamVR endpoint or temporary recording is required.

`SlimePanda.exe desktop-replay [file]` uses a six-board example if no
file is supplied. `desktop-replay --feet` selects the eight-board example.
The first JSON line has schema `slime-panda/desktop/1`, source `synthetic`,
frame count, `end_us` and `summary`. The remaining lines contain the same
`Frame` objects used in Motion Lab: time and ages in microseconds, joints
in metres, knee angles in degrees, confidence in [0,1]. The engine validates
the full stream and selects 60 Hz samples plus the last tick and each
change in solver status, input issue map, head anchoring or hand IK flags.
The second pass emits only those ticks and rechecks the summary. The app
holds at most 12,000 frames spanning at most 180 seconds. More frequent
changes cause an explicit error. Time between frames can vary.

## Validation and limits

```powershell
.\dev.cmd test --release --locked --bin SlimePanda snapshot_selection
$test = Start-Process $app -ArgumentList '--self-test' -PassThru -Wait `
  -RedirectStandardOutput target/desktop-test.txt -RedirectStandardError target/desktop-errors.txt
$test.ExitCode
```

The automated WPF self-test opens a transient window and loads six,
eight and six boards. It exercises fault and recovery navigation, reset,
recalibration, restart, rejects an invalid header and checks rendered limb
pixels in all three views. It draws every snapshot to an offscreen bitmap.
In one release run, the three passes rendered 197, 198 and 197 snapshots.
Medians were 1.234, 1.197 and 1.300 ms; p95 values were 2.239, 2.096
and 2.021 ms. This includes UI updates, layout and offscreen drawing.
The measurements exclude actual display latency and live acquisition.
The separate [recorder stress test](server.md#combined-recording-and-motion-lab-stress-tests)
exercises serialization and stalled consumers without WPF.

After C# whitespace formatting, the release project built without warnings,
but Windows Application Control blocked the rebuilt desktop DLL
(`0x800711C7`) before the self-test could repeat. The final Rust engine
separately replayed a saved eight-board file with 198 snapshots. Manual
screen reader, DPI, file picker and live workload testing remain open.
