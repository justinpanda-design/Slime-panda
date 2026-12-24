# Codex transfer and verification runbook

Start with [CODEX_START.md](../CODEX_START.md) and the
[engineering handoff](../CODEX_HANDOFF.md). These steps are for offline
development. They require neither trackers nor installed VR software.

## Transfer

**Best option:** open the existing `SlimeVR-Next` directory on the owner's
machine. This preserves the local commit history, ignored public fixtures,
SDK fallback and working setup. Inspect status before editing. Keep any
newer changes intact.

The local transfer kit is under `target/codex-handoff-cad2f45/`. It is
ignored and can disappear with `cargo clean`. Preserve the kit separately
before cleaning. `cad2f45` identifies the implementation baseline; the
archives also include the handoff documentation commit.

| File | Contents |
|---|---|
| `SlimePanda-Codex.zip` | Source snapshot under `SlimePanda/`, all tracked docs, tests, examples, lockfile and tools. Also includes the handoff evidence under `SlimePanda/target/codex-handoff-cad2f45/evidence/`. No `.git` directory. |
| `SlimePanda-main.bundle` | Full reachable Git history of `main` including commits and author metadata. Private local transfer only. No ignored files or external data. |
| `SHA256SUMS.txt` | SHA-256 of the ZIP and bundle. Compare to a separately trusted copy if moving between machines. |
| `evidence/` | Fresh offline reports, corpus inventory and source revision. `corpus.csv` identifies 49 BVHs, three original BROAD MATs and three generated binaries by relative path, bytes and SHA-256. |

No original captures, user registry, personal logs, chat transcript,
external repositories, SDK libraries, package caches, datasets, credentials,
compiled programs or installed VR files are part of the source ZIP.
The bundle necessarily includes historical tracked data. Keep both private.
No permission to upload the kit or publish the repository is implied.

For a **fresh** history-preserving checkout, from the kit directory,
choose a new empty destination outside the existing checkout:

```powershell
Get-FileHash .\SlimePanda-Codex.zip, .\SlimePanda-main.bundle -Algorithm SHA256
Get-Content .\SHA256SUMS.txt
git bundle list-heads .\SlimePanda-main.bundle
git clone --branch main .\SlimePanda-main.bundle ..\SlimePanda-local
git -C ..\SlimePanda-local status -sb
git -C ..\SlimePanda-local log -3 --oneline
```

The clone's `origin` points to the local bundle. The original checkout
has no remote. Never clone over the existing workspace. A ZIP extraction
alone is a reading/build copy; it does not preserve commits. If only the
repository travels, `target/` and the transfer kit do not travel with it.

## First checks

From the repository root in Windows PowerShell:

```powershell
git status -sb
git log -5 --oneline
git remote -v
git diff --stat
git diff --cached --stat
.\dev.cmd --version
.\dev.cmd build --release --offline --locked
.\dev.cmd fmt --all --check
.\dev.cmd clippy --workspace --release --offline --locked --all-targets -- -D warnings
git diff --check
```

Tested on Windows x64, Rust 1.100.1 MSVC, Visual Studio C++ tools. On a
normal SDK installation use `cargo` instead of `.\dev.cmd`. The wrapper
can supply local Microsoft.Windows.SDK.CPP.x64 10.0.26100.9457 import
libraries under ignored `upstream/c` for the current command. They are
absent from the archives. `--offline` requires cached locked crates.
If unavailable, identify the missing prerequisites; never silently
upgrade dependencies or weaken system policy. A newer JSON build helper
previously triggered Windows policy here.

### Data-free smoke checks

Use a fresh output directory each run. All paths below are synthetic.
PowerShell can continue after native process failures: check `$LASTEXITCODE`
after each command. Do not pipe a running producer to `Select-Object -First`
when checking success; the reader can close early.

```powershell
$app = '.\target\release\SlimePanda.exe'
$run = Join-Path 'target' ('codex-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $run -ErrorAction Stop
& $app --help
& $app simulate "$run/clean.svr" --seconds 60
& $app simulate "$run/stall.svr" --seconds 60 --stall-ms 200
& $app replay "$run/clean.svr"
& $app evaluate "$run/stall.svr"
& $app compare "$run/clean.svr" "$run/stall.svr"
& $app solve "$run/stall.svr" "$run/stall.jsonl"
& $app demo "$run/motion.html"
& $app session-demo "$run/six.svr"
& $app session-demo "$run/eight.svr" --feet
& $app session-check "$run/six.svr" --output "$run/six.html"
& $app session-check "$run/eight.svr" --output "$run/eight.jsonl"
& $app desktop-replay -- "$run/eight.svr" | Measure-Object -Line
& $app stance-check --stress
& $app bridge-check
& $app bridge-check --pipes --stress
& $app soak-check --cycles 6
& $app network-check --cycles 2 --seed 42
```

Other offline CLI capabilities: `wire-bench` measures synthetic wire work;
`bench <file> --runs 100` repeats in-memory analysis; `play <file>` emits
timed JSON lines to stdout, subject to scheduling and backpressure.
`baseline <file>` scores 20 s warmup, 20 s initial stillness, 40 s turns,
20 s stepping and 20 s final stillness. A continuous synthetic sine trace
should fail stillness checks. `cmu-check <file.bvh>` needs a supported
local clip. `serve`, `record` and `assign` are **outside the authorized
offline workflow**. Never substitute personal captures for the examples.

### Expected synthetic checkpoints

- `session-check` six/eight: 1,426 ticks each, two calibrations, positions
  `[140,0,0]` / `[140,132,135]`, matching orderly disconnections. Eight-board
  desktop stream: 199 lines including the header. Six-board: 198 including
  the header. The time-sampled HTML/JSONL exports have different counts.
- `bridge-check --pipes --stress`: two sessions, six registrations, 234
  position messages, 78 blocked ticks, 42 coalesced, 12 invalidations,
  22 messages ignored before activation, 10 ms simulated origin exposure,
  one abrupt disconnect. Do not mistake success for a live safety pass.
- `soak-check --cycles 6`: 60 virtual seconds, 30,000 ticks, six board
  reconnects, 18 invalidations, 120 coalesced, six duplicates and six late.
  Handoff run: 11.2631 mm peak ankle, 0.5530° peak knee. Wall-clock timing
  varies. `network-check` includes nine base schedules, four sharp controls
  and nine silence schedules; one cycle is ten virtual seconds per profile.

## Verification tiers

Run one Cargo invocation at a time for a given profile on Windows.
Do not replace a binary while its test process is using it. Separate
ordinary build/lock failures from Windows signing enforcement.

```powershell
.\dev.cmd test --workspace --offline --locked --no-fail-fast
.\dev.cmd test --workspace --release --offline --locked --no-fail-fast
.\dev.cmd test --release --offline --locked --bin SlimePanda recording::pipeline
.\dev.cmd test --release --offline --locked --bin SlimePanda bridge::timeline
.\dev.cmd test --release --offline --locked --bin SlimePanda silence_comparison -- --nocapture
.\dev.cmd test --release --offline --locked --bin SlimePanda server::stress::combined_timing -- --ignored --exact --nocapture
.\dev.cmd test --release --offline --locked --bin SlimePanda server::tests::profile_overhead -- --ignored --exact --nocapture
```

After provisioning the opt-in corpora:

```powershell
.\dev.cmd test --workspace --offline --locked --no-fail-fast --quiet -- --include-ignored
.\dev.cmd test --workspace --release --offline --locked --no-fail-fast --quiet -- --include-ignored
.\dev.cmd test --release --offline --locked --bin SlimePanda cmu:: -- --include-ignored --nocapture --test-threads=1
.\dev.cmd test --release --offline --locked --bin SlimePanda motion::broad::optical_replay -- --ignored --exact --nocapture
& $app bridge-check --stress --runs 100
& $app network-check --cycles 60 --seed 20261223
& $app soak-check --cycles 360
```

The last three commands are longer comparisons. For rigorous timing,
warm up, run alone, repeat paired inputs in alternating order and record
hardware/build, wall time, virtual duration, median, p95/p99, max,
availability, sample counts, drops and exact measurement boundaries.
`soak-check --cycles 8640` models 24 h; it is not a 24 h wall-clock test.

## Public data and optional tools

- **CMU:** [source, attribution and clip groups](pose-validation.md).
  Cached files are `target/cmu-validation/<id>.bvh`. The handoff machine
  had 49 files totaling 50,296,846 bytes. The pinned MotionBuilder mirror
  revision is `09a07f54f3bbb58797325f009282d0b2048a2871`.
  For example, `data/002/02_01.bvh` becomes `02_01.bvh` locally; subject
  directories are three digits. Only this conversion is supported.
  Missing corpus files can fail the ignored CMU tests. Consult the
  inventory before any optional public retrieval. Do not redistribute data.
- **BROAD:** [license, reference, method and results](imu-validation.md).
  Three pinned CC BY 4.0 trials 01, 21, 39 at revision
  `7e2f8189bb4a3ac91eae32c69b6bc87f08a6e2ad`. Python 3.11+, standard
  library only. `python` may resolve to a Microsoft Store alias; use an
  existing working interpreter and `-B`. A local Python 3.11 interpreter
  was available in the Blender 4.3 installation. Do not modify that software.
  `python -B tools/imu_test.py` runs five data-free tests.
  `python -B tools/imu_validate.py` verifies cached MAT hashes and
  reports gyro results. `--fixtures` writes three derived `.bin` files
  in ignored `target/imu/broad/`. Only `--fetch` downloads missing
  public files; use it intentionally when online access is appropriate.
  If all fixtures are absent the Rust optical test returns success after
  printing a skip; this is **not** a dataset validation pass. Partial
  fixture sets fail. Verify pair counts with `--nocapture`.
- **Desktop:** [exact commands and prerequisites](desktop.md). Framework-
  dependent WPF with .NET 10 targeting packs and Windows Desktop runtime.
  The recorded SDK was 11.0.101 with .NET 10 packs installed. Build Rust
  release first. Use `desktop/NuGet.Config` (cleared feeds). Before a first
  SDK invocation set `DOTNET_CLI_TELEMETRY_OPTOUT=1` and
  `DOTNET_GENERATE_ASPNET_CERTIFICATE=false` in the command environment.
  During the earlier first restore the SDK reported installing an ASP.NET
  development certificate. It was not manually trusted. This app uses no
  HTTPS. Do not alter certificate stores or security policy.
- **Java:** `tools/Reference.java` and `tools/BridgeReference.java` are
  optional historical reference harnesses. Installed JARs, toolchains and
  upstream source are excluded. Existing wire fixtures support ordinary
  testing without touching installed VR or Unity software.

## Last implementation-cycle checks

| Target | Debug passed | Release passed |
|---|---:|---:|
| `slime-panda` application | 140 | 140 |
| CLI integration | 13 | 13 |
| Protocol library | 1 | 1 |
| Bridge wire integration | blocked | 3 |
| Server loopback integration | blocked | 3 |
| Bridge library unit executable | blocked | blocked |
| **Executed passes** | **154** | **160** |

Both extended workspace commands returned nonzero with blocked targets.
No executed assertion failed in these runs. After the final BROAD noise
comparison was added, the release suite repeated with the same pass counts
and the focused debug BROAD test passed. Five Python tests, release build,
strict release Clippy, Rust/C# formatting and staged whitespace checks
passed. Earlier desktop UI self-test passed; the formatted release rebuild
had zero warnings/errors but its DLL was blocked on repeat launch.

Windows Application Control error 4551 (`0x800711C7` for the DLL) was
intermittent across revisions. Earlier Code Integrity event 3077 identified
a signing-level rejection. Record blocked targets separately, and use only
owner-approved environments. Do not weaken enforcement or claim workspace
success when a test executable never ran.

## Evidence accompanying the ZIP

The handoff smoke run used the locked offline release build at `cad2f45`.
`bridge-check.json`, `bridge-check_--pipes_--stress.json`,
`stance-check_--stress.json`, `soak-check_--cycles_6.json`,
`network-check_--cycles_2_--seed_42.json`, `session-6.json` and
`session-8.json` come from corresponding CLI invocations above.
`cmu-check_target.json` used `target/cmu-validation/02_01.bvh`.
`broad-gyro.txt` is the offline Python report. `release-workspace.txt`
is a filtered test summary retaining target errors and counts. The
inventory contains hashes of locally observed files, not an independent
publisher signature. Treat timing fields as observations, never golden
values. The full technical tables and test definitions remain in Git.

## GitHub workflows

Local test executables can be blocked by Windows Smart App Control (os error 4551). GitHub's Windows runners are not, and are free for this public repository.

- **CI** (`.github/workflows/ci.yml`) runs on every pushed branch: fmt, strict clippy, release tests and `tools/verify.ps1 -Quick`. Failing test lines are published as annotations, readable without signing in at `https://api.github.com/repos/<owner>/<repo>/check-runs/<id>/annotations`.
- **Study** (`.github/workflows/study.yml`) runs on branches named `study/*`. `tools/fetch-corpus.ps1 -Train -Broad` downloads the pinned CMU mirror and BROAD trials and checks every file against `tools/corpus.csv` and `tools/cmu-train.csv`. Results are committed to the `study-results` branch under `results/<branch>/<run>/`. A full run takes 20-40 minutes.
- Check a new run a few minutes in (data download and build) before waiting for the long studies.
- Publishing: the local history carries the owner's personal email on old commits. Never push it directly. Rewrite authors to the GitHub noreply address in a separate clone first and confirm `git log --format='%ae'` shows no personal address.
