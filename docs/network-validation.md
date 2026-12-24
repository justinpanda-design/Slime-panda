# Seeded six-board network simulation

`SlimePanda.exe network-check --cycles 60 --seed 20261223` runs nine
standard trials, four sharp reversal controls and nine silence trials,
each ten minutes long in virtual time. Each standard trial has
the same seated bend, crouch and alternating step as [soak-check](solver.md#offline-reliability-check).
Six boards send at 100 Hz. The headset is clean. A 500 Hz solver consumes
actual board snapshots and checks ankle eligibility through the mock bridge.
This starts at decoded packets, without a UDP socket or real radio.

Each ten-second cycle starts with 700 ms of clean input. The scored
window is 700–8,998 ms inclusive, then clean traffic must restore both
legs by 9,100 ms. The solver remains active across cycles. Three seeded
draws per transmission select loss, delay and duplication; matching draws
are reused across profiles. Delays are uniform in 2 ms steps up to 40 ms.
A ring of 21 slots holds at most five transmissions per board per slot.
Delayed packets can arrive out of order, including after the clean tail
begins. The standard blackout drops all six boards' transmissions at 3,500–3,799 ms
while the body is moving. Combined profiles also duplicate 1% of surviving
packets at arrival. The simulation checks sequence acceptance, expiry,
recovery and withholding of unmeasured foot orientations.

## Debug run, seed 20261223, 60 cycles

The nine original baseline sessions cover 2.7 million solver ticks.
Each profile scored 498,000 potential
ankle observations. Availability includes outages in the denominator.
RMS and peak are 3D errors in mm over available estimates only. Recovery
measures the longest wait from the end of a blackout until both legs
first qualify. The strict preview requires every contributing board's
host receipt age to be below 60 ms.

| Schedule | Available | RMS | Peak | Strict available | Strict RMS | Strict peak | Recovery ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| Clean | 100% | 3.36 | 11.26 | 100% | 3.36 | 11.26 | — |
| Blackout alone | 97.35% | 7.25 | 105.06 | 96.87% | 4.07 | 51.35 | 10 |
| Delay alone | 100% | 9.27 | 51.03 | 100% | 9.27 | 51.03 | — |
| 30% loss alone | 99.03% | 4.16 | 76.52 | 98.72% | 4.04 | 47.91 | — |
| Combined, 0% loss | 97.03% | 11.72 | 132.97 | 96.55% | 9.72 | 89.86 | 64 |
| Combined, 1% loss | 97.00% | 11.81 | 136.16 | 96.52% | 9.80 | 93.95 | 88 |
| Combined, 5% loss | 96.71% | 12.02 | 137.07 | 96.22% | 10.06 | 94.20 | 88 |
| Combined, 15% loss | 95.50% | 12.61 | 136.06 | 94.90% | 10.79 | 93.73 | 88 |
| Combined, 30% loss | 90.24% | 13.94 | 140.40 | 88.66% | 12.22 | 95.93 | 106 |

In the last profile, 984 available ankle observations depended on at
least one source sample aged 100 ms or more. Only the simulator sees
source time. The strict preview excluded all such observations because
the injected delay never exceeds 40 ms. It reduces reported errors by
withholding estimates, with no change to the poses that remain. We have
no measured transit bound and have left the production policy unchanged.
These trials use independent random loss plus a periodic shared outage;
they omit clock skew, varying firmware cadence and interference patterns
outside that model.

## Causal rotation lead (offline only)

Each trial runs five independent solver sessions with identical headset
and board arrivals. The baseline already filters rotations and predicts
from receipt age. The competitor advances each board rotation before
the same filter. It estimates angular velocity from the shortest rotation
between the latest receipt and the oldest receipt within 50 ms, requiring
at least 20 ms of history. Repeated ticks don't extend this history;
missing or zero-confidence poses clear it. The extra lead is
`min(20 ms, 4 ms + 1.5 × observed interarrival jitter)`, capped at 4°.
These are experimental settings. Jitter can increase with loss alone,
and a constant transit delay can produce no jitter at all.

Only rotation, host receipt time, confidence and jitter enter the
estimator. Source times, schedule parameters, reference motion and
reversal timing stay in the simulator. All five paths must agree on ankle
availability and withhold inferred foot orientations. `lead_rms_mm` and
`lead_peak_mm` use all the same available ankles as the baseline, including
those excluded by the strict preview.

`reversal` scores only the moving ankle in the first 100 ms after the
step changes direction (5,800–5,898 ms inclusive). The standard step
slows smoothly through the turn. `sharp_reversals` repeats clean, delay
alone, 30% loss alone and combined 30% loss with a triangular swing: the thigh
rotates 0° → 45° → 0° over 600 ms with an instantaneous change from
+150°/s to −150°/s. The shin stays vertical. This deliberately abrupt
stress case tests how long the old direction influences the estimate.

### Independent numerical check, seed 20261223, 60 cycles

The numbers below come from an independent JavaScript calculation using scalar pitch
angles for these single-axis motions. It replayed the same seeded
arrivals, interarrival statistics, filter and prediction equations,
100 Hz float-rounded headset positions and sagittal leg geometry.
It reproduced the original clean and delay-only RMS and peaks above
to 0.01 mm. It does not exercise Rust quaternion handling or bridge
eligibility. The opt-in Rust test
`cargo test --release --bin SlimePanda pitch_reference_comparison -- --ignored`
checks these reference values within 0.05 mm. It passed in debug and
release for all four controls.

Each cell shows **baseline → lead** in mm. The full window has 498,000
ankles and the turn window has 3,000. Neither control includes loss or
blackout.

| Step and schedule | Full RMS | Full peak | Turn RMS | Turn peak |
|---|---:|---:|---:|---:|
| Smooth, clean | 3.36 → 4.84 | 11.26 → 15.16 | 1.25 → 1.02 | 2.06 → 1.59 |
| Smooth, 0–40 ms delay | 9.27 → 10.44 | 51.03 → 69.83 | 2.41 → 2.02 | 7.16 → 7.20 |
| Sharp, clean | 3.45 → 5.11 | 25.57 → 34.78 | 6.31 → 8.85 | 22.00 → 26.60 |
| Sharp, 0–40 ms delay | 9.84 → 11.06 | 68.19 → 95.88 | 25.10 → 30.07 | 68.19 → 95.88 |

Extra lead reduced RMS around the smooth turn on both schedules. It
increased full-window RMS and peak in every control. At the sharp turn,
the velocity estimate still includes forward motion after the thigh
starts moving back. With delay, peak error rose by 27.69 mm. These
results argue against enabling this heuristic in production.

## Conservative damping (offline only)

The third session starts from the original rotations. It offsets some
of the solver's built-in prediction during fast, steady motion. Each
board uses the shortest rotation between consecutive host receipts.
The offset points back toward the previous raw rotation, increasing
linearly from 0 ms at 60°/s to 3 ms at 120°/s, limited to half the
observed rotation and 0.5°. Damping pauses for 50 ms when successive
rotation vectors have a negative dot product, and whenever measured
interarrival jitter is at least 2 ms. A reversal cannot be detected
until a new observation arrives. Held ticks reuse the result; invalid
poses, zero confidence and gaps over 50 ms reset history.

`damped_receipts` counts changed board rotations at receipt ticks in
the scored window. `damped_rms_mm` and `damped_peak_mm` use the same
ankles as baseline and lead, both overall and in `reversal`.

### Rust debug run, seed 20261223, 5 cycles

`SlimePanda.exe network-check --cycles 5 --seed 20261223` produced
the following **baseline / lead / damped** errors in mm. Counts are
available ankles in the full window and moving ankles in the turn.
These short trials informed the gates; they are not independent validation.

| Motion and schedule | Counts | Changed receipts | Full RMS | Full peak | Turn RMS | Turn peak |
|---|---:|---:|---:|---:|---:|---:|
| Smooth, clean | 41500 / 250 | 4000 | 3.36 / 4.84 / 2.60 | 11.26 / 15.16 / 9.08 | 1.25 / 1.02 / 1.25 | 2.06 / 1.59 / 2.06 |
| Sharp, clean | 41500 / 250 | 3835 | 3.45 / 5.11 / 2.65 | 25.57 / 34.78 / 18.65 | 6.31 / 8.85 / 5.86 | 22.00 / 26.60 / 18.54 |
| Smooth, delay | 41500 / 250 | 0 | 9.36 / 10.45 / 9.36 | 51.03 / 52.97 / 51.03 | 2.21 / 1.65 / 2.21 | 4.92 / 3.83 / 4.92 |
| Sharp, delay | 41500 / 250 | 0 | 9.79 / 10.83 / 9.79 | 55.23 / 58.97 / 55.23 | 21.31 / 24.15 / 21.31 | 51.59 / 51.01 / 51.59 |
| Smooth, 30% loss | 41125 / 225 | 3 | 4.15 / 7.48 / 4.15 | 49.61 / 46.33 / 49.61 | 1.69 / 1.56 / 1.69 | 6.14 / 6.73 / 6.14 |
| Sharp, 30% loss | 41125 / 225 | 3 | 4.66 / 8.12 / 4.66 | 87.06 / 69.78 / 87.06 | 17.05 / 20.54 / 17.05 | 67.45 / 60.75 / 67.45 |
| Smooth, combined 30% | 37464 / 233 | 0 | 13.53 / 13.26 / 13.53 | 119.34 / 105.04 / 119.34 | 2.54 / 2.58 / 2.54 | 7.71 / 8.43 / 7.71 |
| Sharp, combined 30% | 37464 / 233 | 0 | 14.25 / 13.90 / 14.25 | 119.34 / 105.04 / 119.34 | 30.64 / 34.23 / 30.64 | 79.12 / 76.72 / 79.12 |
| Smooth, blackout alone | 40400 / 250 | 3890 | 7.25 / 7.70 / 6.95 | 105.06 / 100.10 / 105.41 | 1.25 / 1.02 / 1.25 | 2.06 / 1.59 / 2.06 |

Damping improved clean sharp-turn RMS and peak over both other paths.
**Regression:** blackout-only peak rose by 0.34 mm over baseline
before rounding, despite lower RMS. Damping also gave up lead's smooth
clean turn improvement and its lower loss-only sharp peak. All delayed
trials fell back to baseline; loss alone changed full RMS by less than
0.001 mm. There is no demonstrated delay compensation here. An earlier
ungated version raised clean sharp-turn RMS to 7.42 mm and delayed
sharp-turn peak to 57.24 mm. Production behavior remains unchanged.

## Holding prediction confidence through a gap (offline only)

The fourth session keeps each board's first positive confidence for the
same host receipt timestamp. This preserves the jitter penalty while
preventing age decay from retracting a prediction during a sudden gap.
The solver still caps the horizon at 20 ms and the advance at 8°. A
new receipt replaces the weight immediately. Missing poses and zero
confidence clear it, so expiry and the receiver's recovery barrier
still apply. No packet schedule or source timestamp enters this policy.

`held_rms_mm` and `held_peak_mm` share the baseline sample set in both
the full and reversal windows. The simulation checks eligibility on
each side at every scored tick and throughout recovery. This also makes
`available_fraction` and `worst_recovery_ms` common to both paths.
`outage` spans [3,500, 3,800) ms; `after_outage` spans [3,800, 3,900) ms,
even if recovery takes longer. Each reports paired available ankles,
all scheduled ankles and peak errors on the pairs. A zero pair count
means neither peak is defined, including schedules without blackout.

### Release, seed 20261223, 60 cycles

`network-check --cycles 60 --seed 20261223` gave these **baseline → held**
errors in mm. Counts are available ankles out of 498,000 for either path.
For every blackout schedule the full peak occurred during the outage.

| Schedule | Available | Full RMS | Full peak | Turn peak |
|---|---:|---:|---:|---:|
| Clean | 498000 | 3.36 → 3.36 | 11.26 → 11.26 | 2.06 → 2.06 |
| Blackout alone | 484800 | 7.25 → 6.02 | 105.06 → 80.98 | 2.06 → 2.06 |
| Delay alone | 498000 | 9.27 → 9.19 | 51.03 → 49.06 | 7.16 → 7.15 |
| 30% loss alone | 493155 | 4.16 → 3.93 | 76.52 → 66.14 | 7.63 → 7.63 |
| Combined, 0% | 483215 | 11.72 → 11.33 | 132.97 → 126.52 | 7.16 → 7.15 |
| Combined, 1% | 483048 | 11.81 → 11.42 | 136.16 → 129.96 | 7.16 → 7.15 |
| Combined, 5% | 481611 | 12.02 → 11.63 | 137.07 → 130.10 | 7.28 → 7.28 |
| Combined, 15% | 475591 | 12.61 → 12.24 | 136.06 → 129.89 | 7.70 → 7.70 |
| Combined, 30% | 449386 | 13.94 → 13.53 | 140.40 → 131.38 | 7.95 → 7.71 |
| Sharp, clean | 498000 | 3.45 → 3.45 | 25.57 → 25.57 | 22.00 → 22.00 |
| Sharp, delay | 498000 | 9.84 → 9.76 | 68.19 → 69.60 | 68.19 → 69.60 |
| Sharp, 30% loss | 493155 | 4.41 → 4.19 | 87.06 → 77.58 | 67.45 → 69.38 |
| Sharp, combined 30% | 449386 | 14.62 → 14.21 | 140.40 → 131.38 | 102.75 → 116.04 |

Blackout alone retained 5,400/18,000 ankles during the gap and 5,400/6,000
immediately afterward. Both paths recovered in 10 ms with a post-gap peak
of 5.13 mm. Combined 30% retained 5,045/18,000 and 2,424/6,000 respectively,
with a worst wait of 106 ms and post-gap peak of 16.95 mm on both paths.
The lower blackout peaks came without any change in coverage or recovery
time. **Regression:** the same policy increased sharp turn peak under
all three stressed schedules, by 13.29 mm at combined 30% despite the
lower full peak. Turn RMS there rose from 30.80 to 30.93 mm.

Five more release trials used `network-check --cycles 5` with the seeds
below. In the sharp combined 30% profile, every outage peak decreased.
Turn peaks increased on two seeds. A shorter run can miss rare reversals.

| Seed | Outage peak mm, baseline → held | Turn peak mm, baseline → held |
|---|---:|---:|
| 7 | 122.64 → 112.46 | 62.49 → 62.39 |
| 77 | 115.95 → 109.94 | 61.89 → 67.25 |
| 2026 | 122.77 → 112.74 | 62.35 → 61.61 |
| 65535 | 131.44 → 121.63 | 72.85 → 79.41 |
| 4294967295 | 118.07 → 108.19 | 51.16 → 51.16 |

### Regression check, release, seed 42, 5 cycles

With delay alone the smooth full-window peak increased from 45.815 to
45.901 mm. For the sharp step, turn RMS increased on all three stressed
schedules: 23.625 → 23.791 mm with delay, 8.037 → 8.072 mm with loss
alone and 28.077 → 28.158 mm with combined 30% loss. Delayed sharp
turn peak rose from 60.379 to 63.002 mm; combined sharp turn peak rose
from 68.807 to 71.355 mm. A held prediction can keep pointing the
wrong way while the next observation is in transit. These synthetic
results do not justify changing live prediction or freshness limits.

## Hold during shared silence (offline only)

The fifth session blends baseline and held confidence using the youngest
host receipt age across all six boards. The held fraction is zero through
30 ms of simultaneous silence (three nominal transmission intervals),
then rises linearly to one at 50 ms. A fresh receipt on any board or a
missing age returns the whole group to baseline immediately. The original
hold still clears each invalid weight, so the blend cannot revive an
expired pose. The gate sees no source clocks, loss settings or motion
labels.

`shared_rms_mm` and `shared_peak_mm` cover the same available ankles as
the other paths overall and in `reversal`. `outage` and `after_outage`
also report `shared_peak_mm`. The per-tick eligibility checks include
both sides throughout recovery, even beyond the 100 ms post-gap window.

### Release comparisons

`network-check --cycles 60 --seed 20261223` produced these errors in mm
on the same sample counts as the preceding 60-cycle hold table. Entries
are **baseline / held / shared**.

| Schedule | Full RMS | Full peak | Turn peak |
|---|---:|---:|---:|
| Blackout alone | 7.25 / 6.02 / 6.05 | 105.06 / 80.98 / 80.98 | 2.06 / 2.06 / 2.06 |
| Combined 30% | 13.94 / 13.53 / 13.76 | 140.40 / 131.38 / 131.38 | 7.95 / 7.71 / 7.95 |
| Sharp, delay | 9.84 / 9.76 / 9.84 | 68.19 / 69.60 / 68.19 | 68.19 / 69.60 / 68.19 |
| Sharp, 30% loss | 4.41 / 4.19 / 4.41 | 87.06 / 77.58 / 87.06 | 67.45 / 69.38 / 67.45 |
| Sharp, combined 30% | 14.62 / 14.21 / 14.44 | 140.40 / 131.38 / 131.38 | 102.75 / 116.04 / 102.75 |

All blackout profiles retained the original hold's outage peak improvement.
Sharp combined turn RMS returned to 30.80 mm from 30.93 mm. Recovery
remained 10 ms for blackout alone and at worst 106 ms for combined 30%;
post-gap peaks matched baseline at 5.13 and 16.95 mm respectively.

**Regressions versus held:** shared silence gave up the isolated loss and
delay RMS gains and some of the combined RMS gain. With sharp loss alone,
full peak rose by 9.48 mm, even as turn peak improved. In five-cycle
repeats on seeds 7, 42, 77, 2026, 65535 and 4294967295, sharp combined
outage peaks matched held and turn peaks matched baseline. That lost
small turn improvements on 7 and 2026, avoided regressions on 42, 77 and
65535, and tied both paths on 4294967295.

Ten-cycle runs on seeds 12345 and 987654 also matched the held sharp
combined outage peaks (121.94 and 113.23 mm) and baseline turn peaks
(64.46 and 87.40 mm). Seed 12345 gave up a 0.91 mm held turn improvement.
Worst recovery took 108 and 118 ms respectively. On both seeds all 13
profiles matched baseline turn RMS, turn peak and post-gap peak.

The shared gap in this matrix occurs during a crouch, well before the turn.

### Blackout across a direction change

`.\dev.cmd test --release --locked --bin SlimePanda blackout_across_direction_change -- --nocapture`
moves the 300 ms blackout across the 5,800 ms reversal, with no other
loss or delay. Two cycles alternate legs. The table covers available
moving ankles in the first 100 ms following the reversal. Both hold
variants had the same peak to two decimal places.

| Gap start (ms) | Available / 100 | Baseline peak (mm) | Hold peak (mm) |
|---:|---:|---:|---:|
| 5740 | 30 | 73.46 | 58.59 |
| 5770 | 60 | 30.85 | 42.72 |
| 5800 | 90 | 89.20 | 111.55 |
| 5810 | 100 | 112.08 | 134.36 |
| 5840 | 100 | 78.71 | 75.74 |

Both legs recovered 10 ms after each gap. Comparisons are paired within
each row; earlier starts hide more of the reversal. Silence alone cannot
identify the change in direction. Three peak regressions keep the shared
hold offline. Actual sensor timing remains open.

### What can be known during a reversal

`same_history_allows_two_opposite_continuations` constructs the same
receipt history through 5,790 ms for two triangular-motion variants. At
5,800 ms the thigh either continues at 150°/s or reverses at that speed.
With no new observation, at 5,880 ms the two possible ankle positions
are 182.96 mm apart (0.44 m thigh, 24° separation). Any single point
estimate has at least 91.48 mm error on one continuation by the triangle
inequality. This bound applies to these two synthetic trajectories only.

`network-check --cycles 2 --seed 42` now reports `strict_pairs`,
`strict_rms_mm` and `strict_peak_mm` inside `reversal`. The existing
strict preview requires all four chain receipts to be under 60 ms old.
These fields score the unchanged baseline on the surviving subset:

| Gap start ms | Baseline pairs / 100 | Strict pairs / 100 | Strict RMS / peak mm |
|---:|---:|---:|---:|
| 5740 | 30 | 0 | unavailable |
| 5770 | 60 | 20 | 23.47 / 30.85 |
| 5800 | 90 | 50 | 35.14 / 54.08 |
| 5810 | 100 | 60 | 52.38 / 77.06 |
| 5840 | 100 | 90 | 31.63 / 66.67 |

At 5,740 ms and with 150 ms stationary heartbeats the strict preview
loses the entire turn. Both error fields are `null` in that case.
Withholding older observations can lower the measured peak while leaving
the user without a pose. Production expiry remains unchanged.

### Stopping and retracing during thigh silence (offline only)

`silence_trials` contains `[schedule, profile]` pairs with a sharp turn,
no random loss or delay and a schedule start (`begin`) in cycle ms.
All profiles also score two experimental ankle estimates in `alternatives`
overall and inside `reversal`, `outage` and `after_outage`. They use the
baseline solve directly, so neither can extend eligibility, change recovery
or produce a foot orientation. These are position experiments; there is no
check that the adjusted ankle still fits the solved skeleton.

For each side, save the eligible baseline ankle at each new thigh receipt.
Clear history when the ankle or receipt age is missing. Blend from baseline
at 30 ms of thigh silence to the following targets at 90 ms, limiting
the correction to 40 mm before blending:

- **Stop:** the ankle at the last receipt.
- **Retrace:** the ankle three receipt intervals earlier (at most 50 ms
  back; otherwise use stop). Stay at baseline if the two successive
  three-interval displacements have negative dot product and span at most
  100 ms. This guards against retracing an already observed turn.

Both use only host times and past or current estimates. Neither sees
the transmission clock, motion labels, gap schedule or reference positions.

`.\dev.cmd test --release --locked --bin SlimePanda silence_comparison -- --nocapture`
reproduces the following results (seed 42, two alternating cycles). Each
cell lists **baseline / shared hold / stop / retrace** in mm on identical
available moving ankles in the 100 ms turn window.

| All-board gap start ms | Pairs / 100 | Turn RMS | Turn peak |
|---:|---:|---:|---:|
| 5740 | 30 | 61.63 / 43.64 / 61.41 / 91.05 | 73.46 / 58.59 / 75.80 / 98.69 |
| 5770 | 60 | 16.14 / 22.38 / 18.35 / 29.17 | 30.85 / 42.72 / 32.79 / 37.49 |
| 5800 | 90 | 55.40 / 67.41 / 54.84 / 36.64 | 89.20 / 111.55 / 93.24 / 58.82 |
| 5810 | 100 | 73.02 / 83.97 / 72.39 / 56.03 | 112.08 / 134.36 / 116.12 / 81.78 |
| 5840 | 100 | 38.05 / 36.98 / 38.35 / 38.05 | 78.71 / 75.74 / 79.25 / 78.71 |

Retrace beat both references on RMS and peak at 5,800 and 5,810 ms.
At 5,740 ms it moved away from the still-advancing ankle, raising peak
by 25.23 mm over baseline. At 5,770 ms it had the highest RMS. Stop
increased turn peak over baseline at every phase. An earlier unguarded
retrace raised the 5,840 ms turn peak to 102.38 mm and the entire outage
peak to 150.27 mm; the guard restored baseline (78.71 and 114.74 mm),
still worse than shared hold (75.74 and 110.10 mm). This phase informed
the guard. On the separate 3,500 ms crouch control, outage peaks were
105.06 / 80.98 / 65.07 / 65.07 mm. Every all-board gap retained 180/600
ankles and both legs qualified again 10 ms after the gap.

### Partial outages and stationary suppression

The same two-cycle test drops either the moving thigh alone at 5,800 ms
or the left and right thighs independently at 5,770 and 5,820 ms. Each
outage lasts 300 ms. The staggered window spans their 350 ms union.
`paired_moving_ankles` counts the stepping side within each window.
Other boards keep sending, so shared hold stays at baseline.

| Schedule | Drops | Window ankles | Turn pairs / 100 | Turn RMS, same order | Turn peak, same order |
|---|---:|---:|---:|---:|---:|
| Moving thigh | 60 | 390/600 | 90 | 55.40 / 55.40 / 54.84 / 36.64 | 89.20 / 89.20 / 93.24 / 58.82 |
| Staggered thighs | 120 | 270/700 | 80 | 47.37 / 47.37 / 47.67 / 46.31 | 104.36 / 104.36 / 104.36 / 93.61 |

For the single thigh outage the unaffected leg retained all 300 samples.
Both schedules recovered 10 ms after the last outage ended, with 190/200
ankles in the next 100 ms.

In [5,750, 6,050) ms the stationary trials skip unchanged pitch
until a heartbeat is due. Five boards are stationary while the moving
thigh keeps sending. Suppressed updates consume no sequence number;
the simulator still draws three random values per nominal slot. Neither
trial drops a transmitted packet. Calibration has already finished.

| Heartbeat ms | Suppressed | Window ankles | Turn pairs / 100 | Turn RMS / peak mm, all four |
|---:|---:|---:|---:|---:|
| 50 | 240 | 600/600 | 100 | 6.31 / 22.00 |
| 150 | 280 | 180/600 | 40 | 9.46 / 22.00 |

At 150 ms the 100 ms expiry and recovery barrier remove both legs even
while the moving thigh is fresh. The last heartbeat at 6,040 ms and the
regular receipt at 6,050 ms allow immediate qualification at window end.
Both trials retain 200/200 post-window ankles. The different turn RMS
reflects which samples survive. Exact pitch equality and fixed heartbeats
are synthetic assumptions; no firmware behavior was measured.

### Delayed arrivals across the turn

The `delayed_silence_comparison` release test repeats the seven outage
schedules with seed 42, six cycles, 15% random loss, 0–40 ms delay and
1% duplication. The gaps apply to transmissions; packets already in
flight can still arrive during silence. Recovery is the worst wait for
both legs after the last scheduled outage ends.

| Outage and start ms | Turn pairs / 300 | Turn peak mm, baseline / shared / stop / retrace | Recovery ms |
|---|---:|---:|---:|
| All 5740 | 104 | 112.62 / 110.46 / 113.35 / 113.35 | 58 |
| All 5770 | 187 | 46.43 / 50.93 / 46.60 / 46.60 | 70 |
| All 5800 | 265 | 102.12 / 116.60 / 104.05 / 95.77 | 66 |
| All 5810 | 265 | 114.78 / 127.99 / 114.60 / 114.32 | 64 |
| All 5840 | 300 | 82.24 / 82.24 / 82.78 / 92.75 | 66 |
| Moving thigh 5800 | 274 | 102.12 / 102.12 / 104.05 / 95.77 | 66 |
| Staggered thighs 5770 / 5820 | 271 | 104.04 / 104.04 / 104.04 / 104.04 | 42 |

At 5,810 ms retrace's advantage over baseline shrank to 0.46 mm.
At 5,840 ms the guard failed to prevent a 10.51 mm regression against
both references. Receipt spacing and the direction of past ankle motion
cannot reliably identify an unseen turn. Keep both alternatives offline.

## Longer run and repeatability

An intermediate release build before the knee endpoint change completed
`network-check --cycles 1920 --seed 20261223`: 5 h 20 min per profile,
48 virtual hours in aggregate, 86.4 million ticks. At 30% combined loss
14,343,126 of 15,936,000 scored ankles were available (90.00%), RMS was
13.83 mm, peak 142.23 mm, and the worst recovery took 186 ms. Of those
available samples 27,136 reached at least 100 ms source age, with a maximum
of 138 ms. The strict preview retained 88.47%, RMS 12.21 mm, peak 99.86 mm.
The longer run exposed larger extremes than the short one.

The final debug build repeated the 60-cycle table's availability, RMS and
peak values. Two-cycle runs for seeds 0, 1, 7, 77, 2026, 20261223, 65535
and 4294967295 gave 87.92–92.17% availability and 13.17–14.61 mm RMS at
30% combined loss. Short runs alone underestimated worst-case recovery.

## Uncertainty policies when a sensor goes quiet (offline only)

`.\dev.cmd test --release --offline --locked --bin SlimePanda uncertainty -- --nocapture`
runs `src/bridge/soak/network/uncertainty.rs`, a test-only module. It does not
change `network-check`, the solver or any production path, and it leaves every
earlier seed and table above untouched. Its random streams use their own salt,
so seeds 20261223 and 42 reproduce exactly. `uncertainty_comparison` prints the
tables below; five further seeds (7, 77, 2026, 65535, 4294967295, 100 trials
each) print one line per policy.

### Method

This is a single-axis model: one thigh pitch angle at 100 Hz, scored at the
0.44 m lever used elsewhere (error mm = 2 × 440 × sin(Δ/2)). It does not run the
six-board solver, Rust quaternion handling or the bridge, so it measures the
policy decision in isolation. The receiver's recovery barrier and the jitter
term in confidence are not modeled. Host arrival is the source time plus a
seeded 0, 2 or 4 ms delay. Measured angles add ±0.05° seeded noise. Truth,
silence schedule, delay and scenario labels stay in the generator. A policy
sees only the receipt log (host time, angle, epoch) and the current host time.
Ticks are 2 ms. Each scenario has 200 seeded trials with a random silence
start phase.

Hard limits belong to the receiver. `guard` removes any output once the last
receipt is 100 ms old or the board has been silent for 1 s, and counts each
removal. All four policies recorded **0 override attempts** in every scenario
and seed. `hard_expiry_is_never_extended` also feeds a deliberately rogue
output to `guard`. In this model the 1 s board limit never binds, because the
100 ms sensor limit always expires first.

| Policy | Value while available | Withdrawn |
|---|---|---|
| `no-change` | Production-like: last receipt plus rate from the last two receipts (only if 50 ms apart or less) × horizon `min(age + 4 ms, 20 ms)`, advance capped at 8°, weighted by confidence `min(1, (100 ms − age) / 85 ms)` | Only at 100 ms |
| `decay` | Same, but the prediction weight reaches 0 at 60 ms, so the output slides back to the last receipt. The last receipt stays available until 100 ms | Only at 100 ms |
| `bounded-hold` | Last receipt plus rate × `min(age + 4 ms, 10 ms)`, full weight, never retracted | Explicitly at 60 ms |
| `abstain` | `no-change` value | Explicitly once `(\|rate\| + 90°/s) × age` exceeds 4° (44 ms at rest, about 17 ms at 150°/s) |

Scenarios (all with seeded parameters):

- `stationary_silent`: still tracker, receipts stop. `disconnected_silent`: the
  limb starts moving at the last receipt (40–160°/s), same silence. **The two
  scenarios emit byte-identical receipts** (asserted for 50 trials), so every
  policy produces identical outputs for both.
- `hidden_reversal`: +150°/s for 300 ms, then a −150°/s reversal 0–20 ms into the silence.
- `slide`: constant 8–16°/s through the silence.
- `seated_quiet`: 80–84° with ±0.4° sway at 0.3 Hz. The firmware sends only changes over 0.15° or a 150 ms heartbeat. Scored over 1 s.
- `pivot`: 60° smoothstep over 400 ms, silent 100–200 ms after it starts.
- `turn`: 45° at 90°/s that stops 0–30 ms into the silence.
- `state_change`: 30° step 0–50 ms into a 150 ms silence, then a new epoch resumes. History clears at the new epoch.
- `stationary_hb50` and `stationary_hb150`: still tracker sending only heartbeats every 50 or 150 ms, with no packet lost. Scored over 1 s.

Windows are 200 ms of silence (300 ms for `state_change`, 1 s for the quiet
scenarios). `avail` is the share of window ticks with a value. `lost` is the
percentage-point drop against `no-change`. **Matched** error covers ticks where
all four policies have a value, so the same samples are compared. `own max` is
each policy's worst error over every tick where it published, which includes
the late ticks matched error excludes. Results are seed 20261223, 200 trials per scenario.

### Results

Entries are mm. Matched mean / p95 / max, then own max, then availability % (lost pp).

| Scenario | Policy | Matched mean / p95 / max | Own max | Avail % (lost pp) |
|---|---|---|---:|---:|
| stationary_silent (4,013 matched) | no-change | 0.55 / 1.46 / 2.53 | 2.53 | 48.12 (0) |
| | decay | 0.50 / 1.32 / 2.51 | 2.51 | 48.12 (0) |
| | bounded-hold | 0.41 / 1.03 / 1.45 | 1.45 | 28.12 (20.00) |
| | abstain | 0.55 / 1.46 / 2.53 | 2.53 | 20.07 (28.05) |
| disconnected_silent (4,013) | no-change | 14.81 / 35.69 / 52.01 | 117.44 | 48.12 (0) |
| | decay | 14.82 / 35.68 / 52.04 | 117.44 | 48.12 (0) |
| | bounded-hold | 14.83 / 35.68 / 52.03 | 69.01 | 28.12 (20.00) |
| | abstain | 14.81 / 35.69 / 52.01 | 52.01 | 20.07 (28.05) |
| hidden_reversal (1,432) | no-change | 6.89 / 23.59 / 38.45 | 113.05 | 48.12 (0) |
| | decay | 6.85 / 23.53 / 37.60 | 112.67 | 48.12 (0) |
| | bounded-hold | 5.93 / 16.54 / 31.27 | 78.12 | 28.12 (20.00) |
| | abstain | 6.89 / 23.59 / 38.45 | 38.45 | 7.16 (40.96) |
| slide (3,647) | no-change | 1.14 / 2.90 / 4.60 | 12.56 | 48.12 (0) |
| | decay | 1.24 / 3.16 / 4.99 | 12.60 | 48.12 (0) |
| | bounded-hold | 1.35 / 3.22 / 4.90 | 7.06 | 28.12 (20.00) |
| | abstain | 1.14 / 2.90 / 4.60 | 4.60 | 18.23 (29.88) |
| seated_quiet (32,066) | no-change | 0.21 / 0.44 / 0.66 | 0.97 | 67.61 (0) |
| | decay | 0.21 / 0.44 / 0.66 | 0.97 | 67.61 (0) |
| | bounded-hold | 0.21 / 0.44 / 0.66 | 0.74 | 41.71 (25.91) |
| | abstain | 0.21 / 0.44 / 0.66 | 0.66 | 32.07 (35.55) |
| pivot (1,133) | no-change | 4.77 / 11.90 / 21.52 | 171.04 | 48.12 (0) |
| | decay | 4.79 / 11.90 / 21.52 | 171.57 | 48.12 (0) |
| | bounded-hold | 7.00 / 18.27 / 23.45 | 94.74 | 28.12 (20.00) |
| | abstain | 4.77 / 11.90 / 21.52 | 21.52 | 5.67 (42.45) |
| turn (1,956) | no-change | 3.73 / 10.42 / 18.58 | 26.19 | 48.12 (0) |
| | decay | 3.75 / 10.53 / 18.34 | 26.47 | 48.12 (0) |
| | bounded-hold | 3.75 / 10.35 / 16.35 | 21.06 | 28.12 (20.00) |
| | abstain | 3.73 / 10.42 / 18.58 | 18.58 | 9.78 (38.34) |
| state_change (18,409) | no-change | 21.91 / 227.83 / 229.94 | 229.94 | 80.07 (0) |
| | decay | 21.90 / 227.81 / 229.92 | 229.92 | 80.07 (0) |
| | bounded-hold | 21.87 / 227.78 / 229.01 | 229.01 | 66.73 (13.33) |
| | abstain | 21.91 / 227.83 / 229.94 | 229.94 | 61.36 (18.70) |
| stationary_hb50 (91,122) | no-change | 0.24 / 0.49 / 0.68 | 0.68 | 100.00 (0) |
| | decay | 0.23 / 0.47 / 0.68 | 0.68 | 100.00 (0) |
| | bounded-hold | 0.22 / 0.44 / 0.53 | 0.53 | 100.00 (0) |
| | abstain | 0.24 / 0.49 / 0.68 | 0.68 | 91.12 (8.88) |
| stationary_hb150 (32,200) | no-change | 0.19 / 0.36 / 0.38 | 0.38 | 65.34 (0) |
| | decay | 0.19 / 0.36 / 0.38 | 0.38 | 65.34 (0) |
| | bounded-hold | 0.19 / 0.36 / 0.38 | 0.38 | 41.31 (24.02) |
| | abstain | 0.19 / 0.36 / 0.38 | 0.38 | 32.20 (33.14) |

Seed 42 gives the same pattern (for example `pivot` p95 13.94 → 14.11 decay,
17.85 bounded-hold; `slide` mean 1.10 → 1.21 decay, 1.35 bounded-hold). The five
extra seeds each reported the same qualitative result: no policy dominated.

### Findings

- **Stationary and disconnected are indistinguishable.** With identical
  receipts, all four policies emit the same value on every tick. The only
  difference is truth. With the same outputs the disconnected tracker's worst
  error is 117.44 mm against 2.53 mm for the stationary one under `no-change`,
  and its matched mean is 14.81 mm against 0.55 mm. No policy in this set reads
  intent from silence, and none can without extending validity.
- **Nothing dominates.** Every policy is worse than `no-change` somewhere on
  matched error or availability:
  - `abstain` matches `no-change` exactly on matched error (it shares the value
    path) but loses 18.70–42.45 pp of availability in every silent scenario and
    8.88 pp even on a healthy 50 ms heartbeat, where a still tracker's pose
    is withdrawn between 44 and 50 ms. Its benefit is the removed tail: own max
    falls 117.44 → 52.01 mm (disconnected), 113.05 → 38.45 (hidden reversal) and
    171.04 → 21.52 (pivot). That tail is simply not published.
  - `bounded-hold` helps hidden reversal (p95 23.59 → 16.54 mm, max 38.45 →
    31.27) and the still tracker, but regresses the **pivot** (mean 4.77 → 7.00,
    p95 11.90 → 18.27, max 21.52 → 23.45) and the slide (mean 1.14 → 1.35). It also
    withdraws at 60 ms, losing 20 pp, 24.02 pp on a 150 ms heartbeat and 25.91 pp when seated.
  - `decay` keeps availability, but regresses slide (mean 1.14 → 1.24, p95
    2.90 → 3.16, max 4.60 → 4.99). On pivot it raises mean 4.77 → 4.79
    and own max 171.04 → 171.57. Its gains (hidden reversal p95 23.59 → 23.53,
    still tracker mean 0.55 → 0.50) are within a few percent of the noise.
- **Hidden abrupt motion is not recoverable.** `no-change` own max exceeds
  110 mm in hidden reversal and exceeds 170 mm in pivot. Silence alone cannot say which way
  the limb turned, matching the same-history bound above. The only tail control
  here is not publishing.
- **State change.** The 30° step contributes 227 mm of error to every policy
  until the resume at 150 ms. History clears at the new epoch, so no policy
  carries the old rate into the new state.
- **Stationary heartbeats.** At 150 ms all policies lose what hard expiry
  removes: 34.66% of ticks, with no policy able to gain it back. `abstain` and
  `bounded-hold` additionally lose 33.14 and 24.02 pp.
- **Hard expiry.** No policy extended validity, and `no_policy_gains_availability_over_no_change`
  checks that none publishes on a tick `no-change` lacks.

### Recommendation

**No promotion.** Keep all three alternatives test-only and leave production
behavior unchanged. The promotion rule was availability no lower and no
matched mean, p95 or max regression in any scenario. `decay` is the only policy
that keeps availability, and it regresses the slide on every seed (mean +0.09 to
+0.12 mm) and the pivot on most. `bounded-hold` and `abstain` cost 20–42 pp of
availability. `abstain` is worth revisiting only as an explicit diagnostic flag
for a consumer that prefers no pose over an unseen tail. That is a product
decision and needs an independent measure of what a withdrawn pose costs in VR.

Limits: single axis, no solver or quaternion path, synthetic delay of at most
4 ms, no recovery barrier, no firmware timing and no measured heartbeat
behavior. Thresholds (4°, 90°/s, 60 ms, 10 ms) were chosen once and not tuned
on these seeds; a tuned variant would need held-out seeds.
