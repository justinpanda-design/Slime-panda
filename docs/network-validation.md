# Seeded six-board network simulation

`SlimePanda.exe network-check --cycles 60 --seed 20261223` runs nine
independent sessions, each ten minutes long in virtual time. Each has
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

2.7 million total solver ticks. Each profile scored 498,000 potential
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
