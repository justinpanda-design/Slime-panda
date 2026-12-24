<#
.SYNOPSIS
Offline Slime Panda verification. Writes one JSON report.

.DESCRIPTION
Runs the data-free checks from docs/codex-runbook.md and records the
revision, toolchain, exact commands, exit codes, wall time, expected
synthetic checkpoints, determinism repeats, public fixture inventory and
Windows Application Control blocks. Nothing here opens a network socket
beyond in-process loopback tests, reads the device registry or touches
installed VR software.

Status words in the report:
  passed        ran and met every expectation
  failed        ran and missed an expectation or exited nonzero
  blocked       Windows refused to start the program (os error 4551)
  missing-data  a public fixture set is absent or partial
  skipped       not requested in this mode

Exit code: 0 when nothing failed or was blocked, 1 when anything failed,
2 when nothing failed but a requested target was blocked or lacked data.

.EXAMPLE
powershell -NoProfile -ExecutionPolicy Bypass -File tools\verify.ps1 -Quick
#>
[CmdletBinding()]
param(
    # Use the existing release build; skip build, format, lint and tests.
    [switch]$Quick,
    # Also run the debug workspace tests.
    [switch]$DebugTests,
    # Also run the ignored CMU and BROAD tests when fixtures are complete.
    [switch]$Corpus,
    # Python 3.11+ for tools/imu_test.py. Default: a working `python`, else Blender's bundled one.
    [string]$Python,
    # Report directory. Default: target/verify/<UTC time>-<revision>.
    [string]$Out
)
Set-StrictMode -Version 2
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$started = Get-Date

function Invoke-Native([string]$File, [string[]]$Arguments, [string]$Log) {
    $info = New-Object System.Diagnostics.ProcessStartInfo
    $info.FileName = $File
    $info.Arguments = ($Arguments | ForEach-Object {
            if ($_ -match '[\s"]') { '"' + ($_ -replace '"', '\"') + '"' } else { $_ }
        }) -join ' '
    $info.WorkingDirectory = $root
    $info.UseShellExecute = $false
    $info.RedirectStandardOutput = $true
    $info.RedirectStandardError = $true
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $p = New-Object System.Diagnostics.Process
    $p.StartInfo = $info
    try { [void]$p.Start() } catch {
        $message = $_.Exception.InnerException.Message
        if (-not $message) { $message = $_.Exception.Message }
        return [pscustomobject]@{ exit = $null; stdout = ''; stderr = $message; ms = 0; start_error = $message }
    }
    $o = $p.StandardOutput.ReadToEndAsync()
    $e = $p.StandardError.ReadToEndAsync()
    $p.WaitForExit()
    $watch.Stop()
    $result = [pscustomobject]@{
        exit = $p.ExitCode; stdout = $o.Result; stderr = $e.Result
        ms = [math]::Round($watch.Elapsed.TotalMilliseconds); start_error = $null
    }
    if ($Log) { Set-Content -LiteralPath $Log -Value ($result.stdout + $result.stderr) -Encoding UTF8 }
    $result
}

function Test-Blocked([string]$Text) { $Text -match 'os error 4551|Application Control policy has blocked' }

function Get-Sha256([string]$Text) {
    $sha = [Security.Cryptography.SHA256]::Create()
    ($sha.ComputeHash([Text.Encoding]::UTF8.GetBytes($Text)) | ForEach-Object { $_.ToString('x2') }) -join ''
}

function Get-Field($Object, [string]$Path) {
    foreach ($part in $Path.Split('.')) {
        if ($null -eq $Object -or -not ($Object.PSObject.Properties.Name -contains $part)) { return $null }
        $Object = $Object.$part
    }
    , $Object
}

function Compare-Expect($Object, [hashtable]$Expect) {
    foreach ($key in ($Expect.Keys | Sort-Object)) {
        $actual = Get-Field $Object $key
        $a = ConvertTo-Json -InputObject $actual -Compress -Depth 8
        $b = ConvertTo-Json -InputObject $Expect[$key] -Compress -Depth 8
        [pscustomobject]@{ field = $key; expected = $Expect[$key]; actual = $actual; ok = ($a -eq $b) }
    }
}

function Remove-Fields($Object, [string[]]$Names) {
    $copy = $Object | ConvertTo-Json -Depth 32 | ConvertFrom-Json
    foreach ($n in $Names) { if ($copy.PSObject.Properties.Name -contains $n) { $copy.PSObject.Properties.Remove($n) } }
    $copy
}

# ---- Source and toolchain -------------------------------------------------
$git = {
    param([string[]]$a)
    $r = Invoke-Native 'git' $a $null
    if ($r.exit -ne 0) { return $null } ; $r.stdout.Trim()
}
$revision = & $git @('rev-parse', 'HEAD')
$dirty = @((& $git @('status', '--porcelain')) -split "`n" | Where-Object { $_ })
$source = [ordered]@{
    revision      = $revision
    branch        = & $git @('rev-parse', '--abbrev-ref', 'HEAD')
    commits       = [int](& $git @('rev-list', '--count', 'HEAD'))
    tracked_files = @((& $git @('ls-files')) -split "`n" | Where-Object { $_ }).Count
    dirty         = $dirty.Count -gt 0
    dirty_files   = $dirty
}
if (-not $Out) {
    $short = if ($revision) { $revision.Substring(0, 7) } else { 'nogit' }
    $Out = Join-Path $root ('target\verify\' + $started.ToUniversalTime().ToString('yyyyMMddTHHmmssZ') + '-' + $short)
}
New-Item -ItemType Directory -Path $Out -Force | Out-Null
$logs = Join-Path $Out 'logs'
New-Item -ItemType Directory -Path $logs -Force | Out-Null
$version = { param($f, $a) $r = Invoke-Native $f $a $null; if ($r.exit -eq 0) { $r.stdout.Trim() } else { $null } }
$toolchain = [ordered]@{
    rustc      = & $version 'rustc' @('--version')
    cargo      = & $version 'cargo' @('--version')
    os         = [Environment]::OSVersion.VersionString
    powershell = $PSVersionTable.PSVersion.ToString()
    cpu_count  = [Environment]::ProcessorCount
}

# ---- Public fixture inventory --------------------------------------------
$manifest = Import-Csv (Join-Path $PSScriptRoot 'corpus.csv')
$groups = [ordered]@{
    cmu          = { param($p) $p -like 'target/cmu-validation/*' }
    broad_source = { param($p) $p -like 'target/imu/broad/*.mat' }
    broad_binary = { param($p) $p -like 'target/imu/broad/*.bin' }
}
$inventory = [ordered]@{}
foreach ($g in $groups.Keys) {
    $rows = @($manifest | Where-Object { & $groups[$g] $_.path })
    $missing = @(); $mismatched = @(); $matched = 0
    foreach ($row in $rows) {
        $file = Join-Path $root $row.path
        if (-not (Test-Path -LiteralPath $file -PathType Leaf)) { $missing += $row.path; continue }
        $hash = (Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($hash -eq $row.sha256 -and (Get-Item -LiteralPath $file).Length -eq [int64]$row.bytes) { $matched++ } else { $mismatched += $row.path }
    }
    $state = if ($matched -eq $rows.Count) { 'complete' } elseif ($matched -eq 0 -and $mismatched.Count -eq 0) { 'missing' } else { 'partial' }
    $inventory[$g] = [ordered]@{ expected = $rows.Count; matched = $matched; missing = $missing; mismatched = $mismatched; status = $state }
}

# ---- Cargo steps ----------------------------------------------------------
$steps = New-Object System.Collections.ArrayList
$tests = New-Object System.Collections.ArrayList
function Add-Step([string]$Name, [string[]]$CargoArgs, [string]$Profile) {
    $log = Join-Path $logs ($Name + '.log')
    $r = Invoke-Native 'cmd.exe' (@('/d', '/c', (Join-Path $root 'dev.cmd')) + $CargoArgs + @('2>&1')) $log
    $text = $r.stdout + $r.stderr
    $status = if ($r.exit -eq 0) { 'passed' } elseif (Test-Blocked $text) { 'blocked' } else { 'failed' }
    if ($Profile) {
        $parsed = @(Read-TestLog $text $Profile)
        foreach ($t in $parsed) { [void]$tests.Add($t) }
        if ($r.exit -ne 0 -and -not ($parsed | Where-Object { $_.status -eq 'failed' }) -and ($parsed | Where-Object { $_.status -eq 'blocked' })) { $status = 'blocked' }
    }
    [void]$steps.Add([pscustomobject]@{ name = $Name; command = 'dev.cmd ' + ($CargoArgs -join ' '); exit_code = $r.exit; wall_ms = $r.ms; status = $status; log = $log.Substring($root.Length + 1) })
    $status
}

# Splits cargo test output into one record per test executable.
function Read-TestLog([string]$Text, [string]$Profile) {
    $current = $null
    foreach ($line in ($Text -split "`r?`n")) {
        if ($line -match '^\s+Running (?:unittests )?(\S+)') {
            if ($current) { $current }
            $current = [ordered]@{ profile = $Profile; target = $Matches[1]; passed = 0; failed = 0; ignored = 0; status = 'failed' }
        } elseif ($current -and $line -match 'test result: (\w+)\. (\d+) passed; (\d+) failed; (\d+) ignored') {
            $current.passed = [int]$Matches[2]; $current.failed = [int]$Matches[3]; $current.ignored = [int]$Matches[4]
            $current.status = if ($Matches[1] -eq 'ok') { 'passed' } else { 'failed' }
            [pscustomobject]$current; $current = $null
        } elseif ($current -and (Test-Blocked $line)) {
            $current.status = 'blocked'; [pscustomobject]$current; $current = $null
        } elseif ($line -match '^\s+Doc-tests') {
            if ($current) { [pscustomobject]$current }; $current = $null
        }
    }
    if ($current) { [pscustomobject]$current }
}

$build = '--offline', '--locked'
if ($Quick) {
    [void]$steps.Add([pscustomobject]@{ name = 'cargo'; command = $null; exit_code = $null; wall_ms = 0; status = 'skipped'; log = $null })
} else {
    [void](Add-Step 'build-release' (@('build', '--release') + $build) $null)
    [void](Add-Step 'fmt' @('fmt', '--all', '--check') $null)
    [void](Add-Step 'clippy' (@('clippy', '--workspace', '--release') + $build + @('--all-targets', '--', '-D', 'warnings')) $null)
    [void](Add-Step 'test-release' (@('test', '--workspace', '--release') + $build + @('--no-fail-fast')) 'release')
    if ($DebugTests) { [void](Add-Step 'test-debug' (@('test', '--workspace') + $build + @('--no-fail-fast')) 'debug') }
}
if ($Corpus) {
    if ($inventory.cmu.status -eq 'complete') {
        [void](Add-Step 'corpus-cmu' (@('test', '--release') + $build + @('--bin', 'SlimePanda', 'cmu::', '--', '--include-ignored', '--test-threads=1')) 'release-corpus')
    } else { [void]$steps.Add([pscustomobject]@{ name = 'corpus-cmu'; command = $null; exit_code = $null; wall_ms = 0; status = 'missing-data'; log = $null }) }
    if ($inventory.broad_binary.status -eq 'complete') {
        $s = Add-Step 'corpus-broad' (@('test', '--release') + $build + @('--bin', 'SlimePanda', 'motion::broad::optical_replay', '--', '--ignored', '--exact', '--nocapture')) 'release-corpus'
        $last = $steps[$steps.Count - 1]
        if ($s -eq 'passed' -and (Get-Content -LiteralPath (Join-Path $root $last.log) -Raw) -match 'Skipping BROAD') { $last.status = 'missing-data' }
    } else { [void]$steps.Add([pscustomobject]@{ name = 'corpus-broad'; command = $null; exit_code = $null; wall_ms = 0; status = 'missing-data'; log = $null }) }
}

# ---- Python data-free tests ----------------------------------------------
if (-not $Python) {
    $cmd = Get-Command python -ErrorAction SilentlyContinue
    if ($cmd -and $cmd.Source -notmatch 'WindowsApps') { $Python = $cmd.Source }
    elseif (Test-Path 'C:\Program Files\Blender Foundation\Blender 4.3\4.3\python\bin\python.exe') {
        $Python = 'C:\Program Files\Blender Foundation\Blender 4.3\4.3\python\bin\python.exe'
    }
}
$toolchain.python = $Python
if ($Python) {
    $log = Join-Path $logs 'python-imu-test.log'
    $r = Invoke-Native $Python @('-B', 'tools/imu_test.py') $log
    $count = if (($r.stdout + $r.stderr) -match 'Ran (\d+) test') { [int]$Matches[1] } else { $null }
    [void]$steps.Add([pscustomobject]@{ name = 'python-imu-test'; command = 'python -B tools/imu_test.py'; exit_code = $r.exit; wall_ms = $r.ms; status = $(if ($r.exit -eq 0) { 'passed' } else { 'failed' }); tests = $count; log = $log.Substring($root.Length + 1) })
} else {
    [void]$steps.Add([pscustomobject]@{ name = 'python-imu-test'; command = $null; exit_code = $null; wall_ms = 0; status = 'missing-data'; log = $null })
}

# ---- Data-free CLI smoke checks ------------------------------------------
$app = Join-Path $root 'target\release\SlimePanda.exe'
$work = Join-Path $Out 'files'
New-Item -ItemType Directory -Path $work -Force | Out-Null
$smoke = New-Object System.Collections.ArrayList
$wall = @('wall_ms', 'tick_p99_upper_us', 'tick_max_ns', 'ticks_over_2ms', 'scenario_timing')
function Add-Smoke([string]$Name, [string[]]$Arguments, [hashtable]$Expect = @{}, [int]$Lines = -1, [switch]$Json, [switch]$Repeat) {
    $a = @($Arguments | ForEach-Object { $_.Replace('{w}', $work) })
    $r = Invoke-Native $app $a (Join-Path $logs ($Name + '.log'))
    $checks = @()
    $status = 'passed'
    if ($r.start_error -or (Test-Blocked $r.stderr)) { $status = 'blocked' }
    elseif ($r.exit -ne 0) { $status = 'failed' }
    $value = $null
    if ($status -eq 'passed' -and $Json) {
        try { $value = $r.stdout | ConvertFrom-Json } catch { $status = 'failed'; $checks += [pscustomobject]@{ field = '(json)'; expected = 'valid JSON'; actual = $_.Exception.Message; ok = $false } }
    }
    if ($value) { $checks += @(Compare-Expect $value $Expect) }
    if ($status -eq 'passed' -and $Lines -ge 0) {
        $n = @($r.stdout -split "`r?`n" | Where-Object { $_ }).Count
        $checks += [pscustomobject]@{ field = '(stdout lines)'; expected = $Lines; actual = $n; ok = ($n -eq $Lines) }
    }
    $digest = $null
    if ($value) { $digest = Get-Sha256 (Remove-Fields $value $wall | ConvertTo-Json -Depth 32 -Compress) }
    if ($status -eq 'passed' -and $Repeat) {
        # Outputs are created exclusively, so the repeat writes beside the first file.
        $b = @($a)
        for ($i = 1; $i -lt $b.Count; $i++) { if ($b[$i - 1] -eq '--output') { $b[$i] = $b[$i] -replace '(\.\w+)$', '.repeat$1' } }
        $again = Invoke-Native $app $b $null
        $same = $false
        if ($again.exit -eq 0) {
            $second = Get-Sha256 (Remove-Fields ($again.stdout | ConvertFrom-Json) $wall | ConvertTo-Json -Depth 32 -Compress)
            $same = ($second -eq $digest)
        }
        $checks += [pscustomobject]@{ field = '(repeat identical, wall-clock fields removed)'; expected = $true; actual = $same; ok = $same }
    }
    if ($checks | Where-Object { -not $_.ok }) { $status = 'failed' }
    [void]$smoke.Add([pscustomobject]@{
            name = $Name; command = 'SlimePanda ' + ($Arguments -join ' '); exit_code = $r.exit; wall_ms = $r.ms
            status = $status; output_sha256 = $digest; checks = $checks
        })
}

if (-not (Test-Path -LiteralPath $app)) {
    [void]$smoke.Add([pscustomobject]@{ name = 'release-binary'; command = $null; exit_code = $null; wall_ms = 0; status = 'failed'; output_sha256 = $null; checks = @([pscustomobject]@{ field = 'target\release\SlimePanda.exe'; expected = 'exists'; actual = 'missing'; ok = $false }) })
} else {
    Add-Smoke 'help' @('--help')
    Add-Smoke 'simulate-clean' @('simulate', '{w}\clean.svr', '--seconds', '60')
    Add-Smoke 'simulate-stall' @('simulate', '{w}\stall.svr', '--seconds', '60', '--stall-ms', '200')
    Add-Smoke 'replay-clean' @('replay', '{w}\clean.svr') -Json -Repeat
    Add-Smoke 'evaluate-stall' @('evaluate', '{w}\stall.svr') -Json -Repeat
    Add-Smoke 'compare' @('compare', '{w}\clean.svr', '{w}\stall.svr')
    Add-Smoke 'solve-stall' @('solve', '{w}\stall.svr', '{w}\stall.jsonl')
    Add-Smoke 'demo' @('demo', '{w}\motion.html')
    Add-Smoke 'session-demo-6' @('session-demo', '{w}\six.svr')
    Add-Smoke 'session-demo-8' @('session-demo', '{w}\eight.svr', '--feet')
    Add-Smoke 'session-check-6' @('session-check', '{w}\six.svr', '--output', '{w}\six.html') -Json -Repeat -Expect @{
        ticks = 1426; packets = 1591; anchored_ticks = 849; calibration_completions = 2
        calibrated_at_us = 516000; last_calibrated_at_us = 2316000
        positions = @(140, 0, 0); invalidations = @(4, 0, 0); registrations = @(1, 0, 0); disconnects = @(1, 0, 0)
    }
    Add-Smoke 'session-check-8' @('session-check', '{w}\eight.svr', '--output', '{w}\eight.jsonl') -Json -Repeat -Expect @{
        ticks = 1426; packets = 2133; anchored_ticks = 847; calibration_completions = 2
        calibrated_at_us = 518000; last_calibrated_at_us = 2318000
        positions = @(140, 132, 135); invalidations = @(4, 5, 5)
    }
    Add-Smoke 'desktop-replay-6' @('desktop-replay', '--', '{w}\six.svr') -Lines 198
    Add-Smoke 'desktop-replay-8' @('desktop-replay', '--', '{w}\eight.svr') -Lines 199
    Add-Smoke 'stance-check-stress' @('stance-check', '--stress') -Json -Repeat
    Add-Smoke 'bridge-check' @('bridge-check') -Json -Repeat
    Add-Smoke 'bridge-check-pipes-stress' @('bridge-check', '--pipes', '--stress') -Json -Repeat -Expect @{
        sessions = 2; registrations = 6; positions = 234; blocked_ticks = 78; coalesced_poses = 42
        invalidations = 12; ignored_before_activation = 22; origin_exposure_ms = 10; abrupt_disconnects = 1
    }
    Add-Smoke 'soak-check-6' @('soak-check', '--cycles', '6') -Json -Repeat -Expect @{
        virtual_seconds = 60; ticks = 30000; board_reconnects = 6; invalidations = 18
        coalesced = 120; duplicates = 6; late = 6
    }
    Add-Smoke 'network-check-2-42' @('network-check', '--cycles', '2', '--seed', '42') -Json -Repeat -Expect @{ seed = 42; cycles = 2 }
}

# ---- Report ---------------------------------------------------------------
$all = @($steps) + @($smoke) + @($tests)
$count = { param($s) @($all | Where-Object { $_.status -eq $s }).Count }
$summary = [ordered]@{
    passed = & $count 'passed'; failed = & $count 'failed'; blocked = & $count 'blocked'
    missing_data = & $count 'missing-data'; skipped = & $count 'skipped'
    tests_passed = 0; tests_ignored = 0; tests_failed = 0
}
foreach ($t in $tests) {
    $summary.tests_passed += $t.passed; $summary.tests_ignored += $t.ignored; $summary.tests_failed += $t.failed
}
$report = [ordered]@{
    schema = 'slime-panda/verify/1'
    mode = [ordered]@{ quick = [bool]$Quick; debug_tests = [bool]$DebugTests; corpus = [bool]$Corpus }
    started = $started.ToString('o'); finished = (Get-Date).ToString('o')
    wall_s = [math]::Round(((Get-Date) - $started).TotalSeconds, 1)
    source = $source; toolchain = $toolchain; corpus = $inventory
    steps = $steps; tests = $tests; smoke = $smoke; summary = $summary
    notes = @(
        'Timing fields are observations on this machine, not golden values.',
        'Synthetic and virtual-time results say nothing about physical accuracy or VR latency.',
        'A blocked target never ran; it is not a pass.'
    )
}
$path = Join-Path $Out 'report.json'
$report | ConvertTo-Json -Depth 12 | Set-Content -LiteralPath $path -Encoding UTF8
Write-Host ("{0} passed, {1} failed, {2} blocked, {3} missing data, {4} skipped; {5} tests passed, {6} ignored" -f `
        $summary.passed, $summary.failed, $summary.blocked, $summary.missing_data, $summary.skipped, $summary.tests_passed, $summary.tests_ignored)
Write-Host "Report: $path"
if ($summary.failed) { exit 1 }
if ($summary.blocked -or (($Corpus) -and $summary.missing_data)) { exit 2 }
exit 0
