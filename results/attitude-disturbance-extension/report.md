# Verified sensor-only disturbance EKF evaluation

Failed one or more gates. Retain the released EKF and nominal MPC defaults.

Audited 88/88 successful traces; pytest: 165 passing tests.
Selected slow_candidate on disjoint development seeds, load walk SD 0.0002 N m/sqrt(s).
Simulations took 19.3 min. All arms used the original MPC deadline.

| Condition | Arm vs baseline | Hold RMSE (deg) | Paired change (95% descriptive bootstrap) | Settled | Torque violations | Fallback (%) | Filter p95 ms | Solver p95 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| iid | candidate (8/8 pairs) | 0.853 / 0.712 | -0.14 [-0.25, -0.04] | 8 / 8 | 0 / 0 | 9.92 / 13.8 | 0.456 / 0.631 | 23.8 / 25.8 |
| constant | candidate (8/8 pairs) | 10 / 0.761 | -9.29 [-10.59, -7.86] | 0 / 8 | 0 / 0 | 57.2 / 49.2 | 0.456 / 0.646 | 46.1 / 40.5 |
| constant-outage | candidate (8/8 pairs) | 10.6 / 0.677 | -9.93 [-11.46, -8.35] | 0 / 8 | 0 / 0 | 47.6 / 47.7 | 0.462 / 0.648 | 46.6 / 39.5 |
| iid | known_load (8/8 pairs) | 0.853 / 0.694 | -0.16 [-0.28, -0.03] | 8 / 8 | 0 / 0 | 9.92 / 7.83 | 0.456 / 0.44 | 23.8 / 22.5 |
| constant | known_load (8/8 pairs) | 10 / 0.744 | -9.31 [-10.59, -7.89] | 0 / 8 | 0 / 0 | 57.2 / 43 | 0.456 / 0.462 | 46.1 / 38.5 |
| constant-outage | known_load (8/8 pairs) | 10.6 / 0.658 | -9.95 [-11.49, -8.37] | 0 / 8 | 0 / 0 | 47.6 / 40.9 | 0.462 / 0.445 | 46.6 / 37 |

Filter and solver p95 entries are medians of per-trial p95; bootstrap intervals are descriptive (eight paired seeds). Oracle uses privileged inputs and is not a release candidate.

| Condition | Arm | Torque RMSE (Nm) | Bias RMSE (rad/s) | Estimator attitude RMSE (deg) | Paired recovery count after outage |
|---|---|---:|---:|---:|---:|
| iid | candidate | 0.0162 / 0.0163 | 0.00547 / 0.00514 | 0.428 / 0.332 | n/a |
| constant | candidate | 0.0188 / 0.00222 | 0.03 / 0.00512 | 6.65 / 0.326 | n/a |
| constant-outage | candidate | 0.0188 / 0.00222 | 0.0318 / 0.00538 | 6.73 / 0.412 | 0 / 8 |
| iid | known_load | 0.0162 / 0 | 0.00547 / 0.00507 | 0.428 / 0.301 | n/a |
| constant | known_load | 0.0188 / 0 | 0.03 / 0.00507 | 6.65 / 0.301 | n/a |
| constant-outage | known_load | 0.0188 / 0 | 0.0318 / 0.00528 | 6.73 / 0.375 | 0 / 8 |

Failed gates by condition:
- iid: robust, timing
- constant: timing
- constant-outage: timing

See protocol.json, freeze.json, trials.json, summary.json, audit.json and regression.xml for the frozen protocol, raw metrics and verification.
These results are specific to the simulated body and schedules. They do not establish recovery under arbitrary disturbance or bias paths.
