# Milestone 6: held-out closed-loop comparison

8 fresh seeds (941200–941207); three scenarios and three state inputs.
Runs are serial and share matched random streams within a case and seed. The controller and
filters retain their pilot settings. Intervals are descriptive, pointwise paired t intervals
over seeds, not time ticks. Missing or failed runs remain in counts.

| Scenario | State input | Settled | Hold RMSE (deg) | Fallback decisions | Late decisions |
|---|---|---:|---:|---:|---:|
| nominal_sensor | exact | 8/8 | 0.5724 | 5/4800 | 0 |
| nominal_sensor | multiplicative | 8/8 | 0.7432 | 444/4800 | 0 |
| nominal_sensor | ukf | 8/8 | 0.7432 | 439/4800 | 0 |
| slew_outage | exact | 8/8 | 0.5724 | 5/4800 | 0 |
| slew_outage | multiplicative | 8/8 | 0.8145 | 447/4800 | 1 |
| slew_outage | ukf | 8/8 | 0.8145 | 447/4800 | 1 |
| bias_mismatch | exact | 8/8 | 0.5724 | 5/4800 | 0 |
| bias_mismatch | multiplicative | 8/8 | 1.0260 | 473/4800 | 1 |
| bias_mismatch | ukf | 8/8 | 1.0255 | 443/4800 | 0 |

See summary.json for all paired contrasts and intervals, and trials.jsonl for trial-level
metrics. The first held-out seed has raw trajectories and per-tick solver logs. One reference
maneuver and a small number of seeds cannot establish general superiority or rare-event bounds.
The timing gate discards late solutions; it is not a hard real-time guarantee.
