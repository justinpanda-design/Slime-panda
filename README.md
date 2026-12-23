# SlimeVR Next — Rust diagnostics

Independent Windows prototype. Phase 0 review and phase 1 measurement tools. This program produces recordings and reports. It does not output SteamVR poses, write tracker settings or flash firmware.

- [Upstream audit and hardware compatibility](docs/audit.md)
- [Architecture, measurements and next experiments](docs/validation.md)

## Offline demo

From PowerShell in this directory:

```powershell
$app = ".\target\release\slime-next.exe"
& $app replay captures/clean.svr
& $app compare captures/clean.svr captures/stall.svr
& $app bench captures/clean.svr --runs 100
```

To regenerate the examples on a fresh checkout, build first, then run:

```powershell
& $app simulate captures/clean.svr --seconds 60
& $app simulate captures/stall.svr --seconds 60 --stall-ms 200
& $app simulate captures/loss.svr --seconds 60 --drop-every 20 --noise-deg 2
```

Files are created exclusively. Choose new filenames for additional runs. `play` streams JSON lines using the original interarrival schedule starting at the first packet. Windows scheduling and stdout backpressure may delay playback. Use `replay` for deterministic calculations independent of wall time. `compare` returns both full reports and candidate minus baseline differences; use matched board assignments, motion and duration. Board numbers are session-local.

## Live recording

`record` temporarily acts as the tracker endpoint. It sends handshake, sensor acknowledgement, bundle capability and keepalive replies. Use it only on a trusted private LAN, outside a VR session. Close the official SlimeVR server first and leave SteamVR off. Start recording before turning on the trackers:

```powershell
$file = "captures/session-$(Get-Date -Format yyyyMMdd-HHmmss).svr"
& $app record $file --seconds 120
& $app replay $file
```

Default bind is `0.0.0.0:6969` for IPv4 discovery broadcasts. `--bind 127.0.0.1:6969` restricts it to software trackers on this PC. Windows may prompt for network access. No firewall changes are automatic. The console reports board connections and five-second totals. No rotations causes an error. Once recording ends, reopen SlimeVR and let trackers reconnect. Restart the trackers if needed. The recorder never launches or closes other programs.

Keep recordings private. The file contains motion but excludes addresses, hardware identifiers, raw handshake payloads and credentials. `captures/`, `.svr`, build products and upstream references are ignored by Git.

## Building

Tested on x64 Windows with stable Rust 1.100.1 MSVC and Visual Studio C++ tools. On a standard installation with a Windows SDK use `cargo` directly. On this PC `dev.cmd` supplies the Microsoft.Windows.SDK.CPP.x64 10.0.26100.9457 import libraries extracted under `upstream/c` for the command's lifetime. The official NuGet package is local only. Keep the lockfile: this environment blocked a build helper from a newer JSON dependency.

```powershell
.\dev.cmd build --release --locked
.\dev.cmd test --release --locked
.\dev.cmd clippy --release --locked --all-targets -- -D warnings
.\dev.cmd fmt --check
```

All application logic and tests are Rust. The `.cmd` helper only locates build tools. No remote or license for distribution has been configured.
