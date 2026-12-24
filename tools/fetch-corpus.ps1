<#
.SYNOPSIS
Fetch the pinned public mocap corpora and verify every file by SHA-256.

.DESCRIPTION
Downloads the CMU MotionBuilder BVH mirror at the revision pinned in
docs/pose-validation.md and places:
  - the 49 evaluation clips listed in tools/corpus.csv into target/cmu-validation/
  - the training clips listed in tools/cmu-train.csv into target/cmu-train/ (-Train)
Then optionally fetches the three pinned BROAD trials with tools/imu_validate.py.
Every copied file must match its manifest size and SHA-256 or the script fails.
Data stays under ignored target/ and is never committed or redistributed.
#>
[CmdletBinding()]
param(
    [switch]$Train,
    [switch]$Broad,
    [string]$Python = 'python',
    [string]$Mirror = 'https://github.com/una-dinosauria/cmu-mocap.git',
    [string]$Revision = '09a07f54f3bbb58797325f009282d0b2048a2871',
    [string]$MirrorDir
)
Set-StrictMode -Version 2
$ErrorActionPreference = 'Stop'
trap { Write-Host "::error title=fetch-corpus::$($_.Exception.Message -replace '\r?\n',' | ')"; exit 1 }
$root = Split-Path -Parent $PSScriptRoot
$src = if ($MirrorDir) { $MirrorDir } else { Join-Path $root 'target\cmu-mirror' }

function Get-Mirror {
    if (-not (Test-Path (Join-Path $src '.git'))) {
        git -c core.autocrlf=false clone --quiet --filter=blob:none --no-checkout $Mirror $src
        if ($LASTEXITCODE) { throw 'mirror clone failed' }
    }
    git -C $src config core.autocrlf false
    git -C $src -c advice.detachedHead=false checkout --quiet --force $Revision
    $LASTEXITCODE -eq 0
}
if (-not (Get-Mirror)) {
    # A cached or interrupted clone can lack objects: start over once.
    Remove-Item -Recurse -Force $src
    if (-not (Get-Mirror)) { throw "checkout of $Revision failed" }
}
function Copy-Verified($Rows, [scriptblock]$SourceOf, [scriptblock]$DestOf) {
    $bad = @()
    foreach ($row in $Rows) {
        $from = & $SourceOf $row
        $to = & $DestOf $row
        New-Item -ItemType Directory -Force -Path (Split-Path $to) | Out-Null
        if (-not (Test-Path -LiteralPath $from)) { $bad += "missing $from"; continue }
        Copy-Item -LiteralPath $from -Destination $to -Force
        $hash = (Get-FileHash -LiteralPath $to -Algorithm SHA256).Hash.ToLowerInvariant()
        if ($hash -ne $row.sha256 -or (Get-Item -LiteralPath $to).Length -ne [int64]$row.bytes) { $bad += "mismatch $to" }
    }
    if ($bad) { throw ("{0} files failed verification:`n{1}" -f $bad.Count, ($bad -join "`n")) }
    $Rows.Count
}

# Evaluation clips: target/cmu-validation/02_01.bvh <- data/002/02_01.bvh
$eval = @(Import-Csv (Join-Path $PSScriptRoot 'corpus.csv') | Where-Object { $_.path -like 'target/cmu-validation/*' })
$n = Copy-Verified $eval {
    param($r) $id = [IO.Path]::GetFileNameWithoutExtension($r.path)
    Join-Path $src ('data\{0:D3}\{1}.bvh' -f [int]($id.Split('_')[0]), $id)
} { param($r) Join-Path $root $r.path }
Write-Host "CMU evaluation clips verified: $n"

if ($Train) {
    # Start clean: a restored build cache can hold an older layout.
    $trainDir = Join-Path $root 'target\cmu-train'
    if (Test-Path $trainDir) { Remove-Item -Recurse -Force $trainDir }
    $rows = @(Import-Csv (Join-Path $PSScriptRoot 'cmu-train.csv'))
    $n = Copy-Verified $rows { param($r) Join-Path $src ('data\' + $r.path) } { param($r) Join-Path $root ('target\cmu-train\' + (Split-Path $r.path -Leaf)) }
    Write-Host "CMU training clips verified: $n"
}

if ($Broad) {
    & $Python -B (Join-Path $PSScriptRoot 'imu_validate.py') --fetch --fixtures
    if ($LASTEXITCODE) { throw 'BROAD fetch or verification failed' }
    & $Python -B (Join-Path $root 'src\motion\drift\broad_yaw.py')
    if ($LASTEXITCODE) { throw 'BROAD drift trace derivation failed' }
    $broadRows = @(Import-Csv (Join-Path $PSScriptRoot 'corpus.csv') | Where-Object { $_.path -like 'target/imu/broad/*' })
    foreach ($row in $broadRows) {
        $f = Join-Path $root $row.path
        if ((Get-FileHash -LiteralPath $f -Algorithm SHA256).Hash.ToLowerInvariant() -ne $row.sha256) { throw "BROAD mismatch $f" }
    }
    Write-Host "BROAD files verified: $($broadRows.Count)"
}
