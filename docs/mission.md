# Slime Panda mission alignment and improvement plan

**Coordinator document · 23 December 2026 · software-only phase**

## Mission

An independent, precise and responsive Rust full-body tracking server for
existing SlimeVR hardware. It should be better in measured precision,
latency, stability, connectivity, drift, setup and diagnosability, while
staying deterministic, bounded, private and runnable without a UI.

Every change is checked against five tests before merge:

| Test | A change passes when |
|---|---|
| Evidence | It has a matched baseline vs candidate on seeded data, with mean, p95, max and availability. |
| No tail harm | No scenario gets a worse worst case or loses availability, unless documented and accepted by the owner. |
| Truth separation | Simulator truth, sample time and mocap stay outside estimators. |
| Bounded | Memory, queues and per-tick cost stay capped and measured. |
| Boundary | Software only. Nothing touches hardware, LAN, live VR, the real registry or publication. |

A result that only improves a mean stays an offline experiment.

## Test bed: simulated spaces in virtual time

Real public mocap drives the pipeline faster than real time:

```text
CMU BVH clip  ->  segment truth at mount points
              ->  virtual IMU (fused quaternion + bias walk, noise, mount offset, wobble, lag)
              ->  SlimeVR packets (type 17 / bundle 100)
              ->  virtual Wi-Fi (burst loss, heavy-tail jitter, reorder, skew, reboot)
              ->  tracking + calibration + solver at virtual 500 Hz
              ->  score against mocap truth
```

BROAD supplies measured gyro and optical references for sensor-level drift.
Held-out CMU subjects are never used for tuning. Every run reports its
speedup (virtual seconds per wall second).

## Workstreams

| Area | Branch | Question | Status |
|---|---|---|---|
| Reproducibility | `panda/repro-report` | Can one command prove the state of the build? | `tools/verify.ps1` written; quick mode 20/20 |
| SVN3 faults | `panda/svn3-faults` | Do synchronized sessions reproduce the soak fault results? | running |
| Silence policy | `panda/stationary` | Can stationary and disconnected trackers be handled better? | done, no promotion |
| Bridge safety | `panda/bridge-safety` | How long can a stale pose stay visible, and can the client stop it? | running |
| Mocap simulation | `panda/mocap-sim` | End-to-end error on real motion, faster than real time | running |
| Drift | `panda/drift` | Which magnetometer-free heading correction helps without harming turns? | running |
| Connectivity | `panda/connectivity` | Detection, recovery and fuzz robustness on a realistic Wi-Fi model | running |

### Silence policy result (`panda/stationary`)

Stationary and disconnected trackers produce byte-identical input, so no
receive-side policy can tell them apart. Decay regressed slide on every seed.
Bounded hold and abstain lost 13 to 43 percentage points of availability.
Decision: keep no-change. The fix has to come from more information. Examples
are a firmware heartbeat that marks the tracker as still, or a stillness flag
in the packet. Both need owner approval because they touch firmware or protocol.

## Proposed improvements by area

Ranked by expected value per unit of risk. Items marked **owner** need a
separate decision.

### Tracking accuracy
1. Score the solver end to end on all 49 CMU clips through the mocap
   simulation, with per-joint error, knee angle and availability.
2. Body proportions from motion: fit segment lengths from neutral and squat
   poses in the simulator, then compare with configured dimensions. This is
   similar in spirit to SlimeVR AutoBone.
3. Mount calibration from motion: estimate each tracker's mounting rotation
   from a short guided movement (e.g. leg swings) instead of neutral pose only.
   Measure accuracy against the known simulated mount error.
4. Learned pose prior, offline only. Sparse-IMU pose estimators (DIP, TransPose,
   PIP, TIP, DynaIP) use priors learned from large mocap sets. Those sets
   (AMASS, DIP-IMU, TotalCapture) have non-commercial research licenses.
   **Owner** decision before any use.

### Latency and responsiveness
5. Measure end-to-end virtual latency in the simulator (sample to solved pose)
   and tune prediction lead against CMU motion, with tail checks on fast turns.
6. Per-board jitter estimate (RFC 3550 style) to pick prediction lead per tracker.

### Drift
7. Kinematic-chain relative-yaw constraints and still-period bias estimation,
   compared under true turns, pivots and seated rotation (`panda/drift`).
8. Report a heading-confidence value per tracker so the UI can ask for a
   quick reset rather than silently correcting.

### Connectivity
9. Burst-aware loss model, adaptive liveness with hard caps, epoch handling on
   reboot, 64-board scale and a deterministic decoder fuzzer (`panda/connectivity`).
10. A stillness heartbeat field in the protocol. **Owner**: protocol and
    firmware changes.

### Safety and VR output
11. Mock-proven invalidation under activation loss, missing acknowledgements
    and process death (`panda/bridge-safety`). Live use stays gated. **Owner**.

### Setup, diagnostics and accessibility
12. Guided setup in Motion Lab using synthetic sessions: role check, mount
    check, calibration preview, plain-language issue list.
13. One health score per tracker (link quality, drift confidence, calibration
    age) shown in both UIs.
14. Keyboard and screen-reader pass on Motion Lab and the desktop client.

### Engineering
15. `tools/verify.ps1` as the single gate before every merge, with the JSON
    report kept under ignored `target/verify/`.
16. Windows Application Control signing path. **Owner** or administrator.

## Owner decisions, 23 December 2026

The owner approved the project as open source and approved the items marked
**owner** above. What that means in practice:

| Item | Decision | Still needs |
|---|---|---|
| License | MIT OR Apache-2.0, same as SlimeVR | nothing |
| Learned pose prior | approved | AMASS, DIP-IMU and TotalCapture need a sign-in and have non-commercial terms. Start with open CMU data. Keep restricted-data weights out of the repo. |
| Stillness heartbeat | approved as a protocol and firmware design | flashing real boards is a physical test, done with the owner present |
| Live VR bridge | approved in principle | a real SteamVR session needs the owner present, plus a fail-safe plan |
| Windows signing | approved | a code-signing certificate or an administrator policy change, which only the owner can provide. Enforcement is never bypassed. |

## Merge rules for bot branches

1. Each branch rebases onto `main` and passes `tools/verify.ps1` in full mode.
2. Results tables and negative findings go into the matching doc.
3. Default behavior changes need no-regression evidence on every existing test
   and a written rollback.
4. Merges are local fast-forward or merge commits. Nothing is pushed.
5. The owner's uncommitted dashboard work in the main checkout is never
   included or changed by a bot merge.

## Status, 24 December 2026

Public repository: https://github.com/justinpanda-design/Slime-panda (MIT OR Apache-2.0).

| Area | Result | Default changed? |
|---|---|---|
| Reconnect window | Hostile Wi-Fi, 32 boards: false disconnects 4 -> 0, wrong refusals 5 -> 0, stale accepted 216 -> 9; no other profile changed | yes (rollback: revert 3087c13) |
| Stillness (still vs dead tracker) | 100% still availability on a clean link; dead tracker withdrawn in ~78 ms | no, opt-in `Board::liveness`; server needs the 100 ms poll (docs/server.md) |
| Drift `zupt_wb` | No harm in 16 scenarios; standing 12.8 -> 0.55 deg | no, opt-in `motion::stillbias` (needs a head anchor) |
| Calibration `axis-gated` | Realistic posture, drift held-out ankle RMS 83.6 -> 74.3 mm; 0 clips worse anywhere | recommended; live server needs a guided-walk step to use it |
| Pose prior gap fill | `ridge+motion`: held-out gap ankle RMS 143.7 -> 98.5 mm, no held-out clip >5 mm worse | no; two development clips still +142 mm |
| Sender timestamp | True jitter and sample age measurable | needs firmware change (docs/firmware/timestamp.md) |
| Protocol fuzzer | 120 million cases, no panic | n/a |

Every result above is simulated (CMU mocap, BROAD, synthetic Wi-Fi). None is a physical measurement.
