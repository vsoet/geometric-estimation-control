# GSE final verified evaluation and closeout

Failed one or more gates. Retain the released EKF and nominal MPC defaults.

Audited 48/48 successful traces; pytest: 165 passing tests.
Frozen candidate FastDisturbanceEKF, load walk SD 0.0002 N m/sqrt(s).
Simulations took 10.2 min. All arms used the original MPC deadline.

| Condition | Arm vs baseline | Hold RMSE (deg) | Paired change (95% descriptive bootstrap) | Settled | Torque violations | Fallback (%) | Filter p95 ms | Solver p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| iid | candidate (8/8 pairs) | 0.773 / 0.63 | -0.14 [-0.21, -0.07] | 8 / 8 | 0 / 0 | 10.1 / 14.9 | 0.374 / 0.439 | 23.6 / 25.7 |
| constant | candidate (8/8 pairs) | 9.31 / 0.703 | -8.61 [-9.84, -7.46] | 1 / 8 | 0 / 0 | 60 / 40 | 0.39 / 0.447 | 41.3 / 36.8 |
| constant-outage | candidate (8/8 pairs) | 9.6 / 0.842 | -8.76 [-10.44, -7.24] | 1 / 8 | 0 / 0 | 49.6 / 30.7 | 0.384 / 0.46 | 41.4 / 36.6 |

Filter and solver p95 entries are medians of per-trial p95; bootstrap intervals are descriptive (eight paired seeds). The outage hold error is descriptive, not a release gate.

| Condition | Arm | Torque RMSE (Nm) | Bias RMSE (rad/s) | Estimator attitude RMSE (deg) | Paired recovery count after outage |
|---|---|---:|---:|---:|---:|
| iid | candidate | 0.0162 / 0.0163 | 0.00427 / 0.00387 | 0.488 / 0.357 | n/a |
| constant | candidate | 0.0172 / 0.00231 | 0.0272 / 0.00387 | 6.06 / 0.356 | n/a |
| constant-outage | candidate | 0.0172 / 0.00231 | 0.0293 / 0.00434 | 6.19 / 0.455 | 0 / 8 |

Failed gates by condition:
- iid: fallback, filter_latency
- constant: none
- constant-outage: filter_latency

See protocol.json, frozen-source, trials.json, summary.json, audit.json and regression.xml for the frozen protocol, raw metrics and verification.
These results are specific to the simulated body and schedules. They do not establish recovery under arbitrary disturbance or bias paths.

## Fallback classification and settling losses

| Scenario | Iteration-limit fallbacks | Wall-clock fallbacks | Deadline events including overlap | Paired settling losses |
|---|---:|---:|---:|---|
| iid | 483 / 715 | 0 / 0 | 3 / 3 | none |
| constant | 2.88e+03 / 1.92e+03 | 1 / 0 | 35 / 0 | none |
| constant-outage | 2.38e+03 / 1.47e+03 | 0 / 0 | 48 / 6 | none |

Full gate matrix (not applicable is shown as null):

```json
{
  "iid": {
    "complete": true,
    "hold": true,
    "settling": true,
    "torque": true,
    "fallback": false,
    "filter_latency": false,
    "solver_latency": true
  },
  "constant": {
    "complete": true,
    "hold": true,
    "settling": true,
    "torque": true,
    "fallback": true,
    "filter_latency": true,
    "solver_latency": true
  },
  "constant-outage": {
    "complete": true,
    "hold": null,
    "settling": true,
    "torque": true,
    "fallback": true,
    "filter_latency": false,
    "solver_latency": true
  }
}
```
