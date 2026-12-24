# Learned pose prior (plan and training data; no model yet)

Status: **data and plan only.** No prior code, model or result exists yet. The
solver is unchanged. The work stopped on the owner's budget limit after the
training corpus was fetched and its manifest written.

## Training data

Source: the pinned CMU mirror revision `09a07f54f3bbb58797325f009282d0b2048a2871` of
`github.com/una-dinosauria/cmu-mocap` (CMU data is free to use; do not redistribute).
AMASS, DIP-IMU and TotalCapture are not used (sign-in, non-commercial).

| Quantity | Value |
|---|---|
| BVH files in the mirror | 2,548 (3,229,831,313 bytes), under the 5 GB limit, so no subsetting |
| Excluded: ten held-out subjects (6, 9, 82, 85, 90, 91, 104, 115, 118, 125) | never downloaded |
| Excluded: the 49 pinned evaluation clips | never added to training |
| Downloaded to `target/cmu-train/` (git-ignored) | 2,245 files, 2,942,977,523 bytes |
| Manifest | `tools/cmu-train.csv`: path, bytes, SHA-256, git blob SHA-1 |

Every file's git blob SHA-1 was checked against the pinned tree (0 mismatches). The
files were fetched with `curl.exe` from `raw.githubusercontent.com` at the pinned
revision. A PowerShell script file was blocked by the execution policy and was not
bypassed; the commands were run inline instead.

The 39 development evaluation clips share subjects with training clips. Dev numbers
are therefore same-subject, other-clip. Only the held-out split is subject-independent.

## Plan (not done)

Opt-in layer between the virtual network and `Solver::step`, rewriting snapshots only.
The default solver, `src/sim/**` and the profiles stay untouched.

1. Descriptor: hip-relative rotation vectors of both thighs and shins (12 values).
   Left/right mirror augmentation (`(x,y,z)` becomes `(x,-y,-z)` for rotations).
2. Models: hold-last control, ridge regression on the residual from the last value,
   and k-nearest-neighbour lookup. Both learned models are generated from the
   manifest at test time; no weights are committed.
3. Uses: (a) fill a lost leg tracker for up to N ms after the solver's own 100 ms
   stale limit, (b) report error stratified by hidden motion size to measure the
   hidden-knee-bend and opposite-motion cases, (c) foot direction from the six boards
   against the current level-foot rule.
4. Evaluation through a copy of the `mocap-sim` loop (reusing `src/sim` sources with
   `#[path]`), all five profiles, development and held-out splits: ankle and knee
   RMS, p95, max, availability, per-clip regressions on ticks both variants score.
5. Promotion rule from `docs/mission.md`: no tail regression on any clip, otherwise it
   stays an offline experiment.

## Verdict

None. There is no evidence for or against a learned prior yet.
