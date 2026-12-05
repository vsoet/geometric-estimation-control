# Verified persistent-load follow-up

The trace audit reconstructed 92 completed trajectory packets across 92 scheduled runs. The simulation batch took 18.7 minutes on the project laptop.

| Held-out load | Policy | Candidate | Mean hold RMSE, baseline / candidate (deg) | Paired change (95% descriptive interval) | Settled | Fallback % | EKF p95 ms | Solver p95 ms |
|---|---|---|---:|---:|---:|---:|---:|---:|
| iid | iterations | known_load | 0.905 / 0.774 | -0.131 [-0.183, -0.082] | 8/8 / 8/8 | 7.75 / 7.90 | 0.489 / 0.485 | 22.87 / 23.61 |
| iid | iterations | bias_rw_x10 | 0.905 / 1.021 | +0.115 [+0.073, +0.159] | 8/8 / 8/8 | 7.75 / 10.85 | 0.489 / 0.485 | 22.87 / 24.03 |
| constant | iterations | known_load | 8.666 / 0.788 | -7.878 [-9.214, -6.357] | 4/8 / 8/8 | 57.21 / 30.67 | 0.485 / 0.473 | 42.31 / 32.28 |
| constant | iterations | bias_rw_x10 | 8.666 / 11.579 | +2.913 [+2.323, +3.497] | 4/8 / 3/8 | 57.21 / 48.88 | 0.485 / 0.475 | 42.31 / 41.88 |
| iid | deadline | bias_rw_x10 | 0.905 / 1.021 | +0.115 [+0.073, +0.159] | 8/8 / 8/8 | 7.75 / 10.85 | 0.458 / 0.453 | 22.86 / 24.07 |
| constant | deadline | bias_rw_x10 | 8.666 / 11.579 | +2.913 [+2.323, +3.497] | 4/8 / 3/8 | 57.21 / 48.88 | 0.467 / 0.471 | 41.69 / 41.82 |

## What this distinguishes

Supplying the exact persistent body torque to the estimator only changed the mean hold RMSE by -7.878° and the settling count from 4 to 8 out of 8 matched diagnostic pairs. Rate RMSE was 0.0325 / 0.0045 rad/s and bias RMSE was 0.0252 / 0.0045 rad/s (baseline / oracle). The probe tests omitted torque in the estimator, not the efficacy or identifiability of an estimated disturbance state.

Changing just the assumed bias random walk changed constant-load hold RMSE by +2.913° under the same untimed-deadline diagnostic. This tests one large perturbation, not all bias models or jointly estimated load/bias.

## Decision and original reference

The fixed bias-RW candidate does not pass all predeclared screening gates. Keep the frozen multiplicative EKF and nominal MPC defaults, and do not treat the oracle as a deployment candidate.

- heldout/iterations/iid/bias_rw_x10: hold_pass, robustness_pass
- heldout/iterations/constant/bias_rw_x10: hold_pass, robustness_pass
- heldout/deadline/iid/bias_rw_x10: hold_pass, robustness_pass
- heldout/deadline/constant/bias_rw_x10: hold_pass, robustness_pass

Original nominal MPC baseline, with deadline policy (12 seeds per load):

| Original load | Hold RMSE (deg) | Settled | Fallback % | Solver p95 (ms, pooled) |
|---|---:|---:|---:|---:|
| iid | 0.837 | 12/12 | 8.26 | 21.86 |
| constant | 8.676 | 2/12 | 56.31 | 45.14 |

The original run had no applied violations. See its [report](../attitude-stochastic-mpc/report.md). Use the same-seed baseline columns above for actual effect estimates; new solver p95 is a median of per-trial p95s, not a pooled p95. The new held-out groups have eight seeds per law and draw different loads, so do not subtract the archived and fresh estimates as if paired. Original and current timing can differ with machine load; a missed wall deadline may change the applied command.

Machine-readable evidence: [paired summary](summary.json), [all trial metrics](trials.json), [frozen protocol](config.json), [trace audit](audit.json), [regression tests](regression.xml).
