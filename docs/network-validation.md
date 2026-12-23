# Seeded six-board network simulation

`SlimePanda.exe network-check --cycles 60 --seed 20261223` runs nine
standard trials plus four sharp reversal controls, each ten minutes long
in virtual time. Each standard trial has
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
begins. The blackout drops all six boards' transmissions at 3,500–3,799 ms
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

Each trial runs three independent solver sessions with identical headset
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
reversal timing stay in the simulator. All three paths must agree on ankle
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
checks these reference values within 0.05 mm. It passed in debug for
all four controls; Windows Application Control blocked the release test.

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
