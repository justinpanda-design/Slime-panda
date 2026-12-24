# Offline yaw validation

Run `cargo run --offline --bin SlimePanda -- stance-check --stress` and inspect
`relative_yaw` and its `held_out` group. Run `cargo test --offline --bin SlimePanda stance::yaw`
for the regression checks. All observations and motion are synthetic. The
independent thigh heading cue is hypothetical; the headset and six IMUs do
not supply it. No correction here runs in live tracking.

## Competing strategy

The aligned baseline subtracts the mean offset from ten paired neutral samples.
Every ten ticks it estimates the signed yaw from the measured thigh hinge to
the aligned cue. The first valid observation sets the correction; later updates
move it a quarter of the way toward the observation. It rejects discrepancies
above 12° and expires after 30 ticks without an accepted observation.

The gated variant also rejects observations more than 2° from the last trusted
filtered correction (initially zero). The threshold assumes slow drift compared
with the original +4° reference step. Only the consistency check retains that
value after expiry. The solver then uses the measured thigh until a consistent
cue returns. `gated_rejections` counts rejected observations, excluding missing
cues; `gated_fallback_ticks` counts all ticks without an applied correction.
Neither strategy receives the event time or ground truth.

## Results

Each row scores 1,000 ticks of hip-relative ankle error against analytic
two-link motion using the constrained leg solver. Values are millimetres,
rounded to two decimals. Current, aligned and gated columns are RMS over the
whole trial, including fallback. Peak is the largest gated error.

| Trial | Current | Aligned | Gated | Peak | Rejected | Fallback ticks |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Original +4° reference step at tick 500 | 0.00 | 3.99 | 0.06 | 0.17 | 50 | 480 |
| Held out: genuine leg turn | 3.41 | 3.42 | 3.42 | 7.04 | 0 | 0 |
| Turn with −5° reference step | 3.41 | 6.71 | 3.41 | 7.04 | 63 | 610 |
| Turn with −5° slip over 400 ticks | 3.41 | 5.49 | 5.49 | 14.99 | 0 | 0 |
| Turn with +5° step in both IMUs | 6.86 | 3.46 | 6.86 | 15.97 | 63 | 610 |
| Turn with 10° common drift and cue gap | 9.42 | 4.98 | 9.17 | 24.43 | 40 | 580 |

The five held-out cases use the same fixed gate. They add a 35° leg turn
and return relative to the moving hip between 25% and 65% of the trial.
Both bones and the cue follow the turn. They share a separate noise sequence
(±0.35° per local axis), −3° initial cue offset and ±0.4° jitter at 0.23
radians of phase per tick. Steps and slip start at tick 367, between samples.
The gap case ramps drift over the whole trial and omits cues at ticks 400–599.
These are deterministic scenario checks with shared motion and noise, so
they do not estimate population error or false rejection rates.

The gate protects against an abrupt cue shift by giving up correction. The
opposite IMU step produces the same discrepancy and needs the correction
the gate discards. Gradual slip stays inside the gate, and drift during a
gap can prevent reacquisition indefinitely. The turn assumes time-matched
observations; latency, mounting changes in other axes, and recorded human
motion remain untested. These regressions rule out automatic use on this
evidence alone.

## Per-tracker drift estimators without a reference

[drift.md](drift.md) tests the case this page could not: no independent cue,
only the five body IMUs. It compares kinematic hinge constraints (heading
and angular-rate forms), stationary yaw-rate bias estimation and gait-cycle
heading consensus. It uses synthetic motion, BROAD gyro drift and CMU motion
across true turns, pivots, seated leg rotation, a slow twist and the biased-reference trap.
Each method fails at least one of them. A slow 0.15°/s twist is absorbed as bias
(17.98° self-inflicted), seated tibial rotation is read as hinge drift
(13.48°), and a truly rotated torso is "corrected" by the gait consensus
(20.00°), which is the mirror of the biased-reference trap above. No automatic
yaw correction is promoted, and there is no runtime flag.