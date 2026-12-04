# Scenario MPC: protocol and derivation

This extension is a simulation-only comparison on the existing rigid-body
attitude model. It changes the prediction objective, not the estimator,
actuator, reference, optimizer, or PD fallback.

Let x=(R, omega) be the filter estimate, F_h the existing midpoint-rate /
Cayley discrete predictor, and u_k the bounded commanded torque. For each
disturbance path d^j, start at the same estimate and propagate
x^j_(k+1)=F_h(x^j_k,u_k+d^j_k). The plant convention is
J omega_dot = u+d-omega cross (J omega). The input bounds apply to u,
not the external disturbance. For each scenario evaluate the nominal
cost: squared chordal rotation error (weighted Frobenius norm), squared
body-rate tracking error after transporting the reference rate, terminal
tracking multiplier, and squared deviation from feedforward torque.
Choose one shared sequence u_0,...,u_(H-1) to minimize the average of those
costs over the six paths. This gives a single nonlinear box-constrained
problem with 3H decision variables. A shared sequence cannot anticipate
which disturbance occurs; the next control tick re-estimates and solves
again. A single zero-disturbance path gives nominal MPC exactly.

The scenario distribution is a six-point approximation: for j=1,2,3,
take plus and minus a_j e_j with probability 1/6 each, constant on the
prediction horizon. Its mean is zero by sign symmetry; its covariance is
diag(a_j^2/3), equal to the single-tick covariance of independently uniform
components with half-width a. It does not reproduce the full uniform law.
The persistent paths model a held unknown load; they deliberately do not
match the temporal law of the i.i.d. trial stratum. This is a risk-neutral
finite-scenario objective, not a scenario tree with recourse, a
chance-constraint guarantee, or robust performance certification.
For context on the distinction, see [Mesbah, Di Cairano, and Kolmanovsky,
Stochastic Model Predictive Control](https://merl.com/publications/TR2017-217).

## Frozen comparison

- Fresh seeds 941001 through 941012; two strata (i.i.d. and constant loads).
  The same seed and temporal law are used by both controllers in each pair.
  Both strata use six times the prior nominal disturbance half-width as a
  stress case, not a new claim about real hardware. Constant trials draw a
  continuous uniform vector, not one of the six optimization points.
- Both arms start from the same plant/filter state, use the same sensor
  innovations and external disturbance draws, and use the multiplicative
  EKF. Actual sensor readings may diverge because trajectories differ.
- Fixed nominal horizon, weights, SQP iteration cap, and 50 ms decision
  budget. A warm-up decision is discarded per arm per pair; serial runs
  counterbalance arm order. Timeout fallback uses the existing policy:
  a late decision is only detected after the solver returns.
- Primary tracking metric: paired change in hold RMSE, with a paired
  bootstrap interval by seed within stratum. Also report slew RMSE,
  settling, actuator limits, median/p95/p99 solve and decision durations,
  deadline misses and fallback categories. Timing is specific to this
  machine, not a real-time guarantee.

From the repository root, with the locked project and MPC dependencies
installed, run:

```powershell
$env:PYTHONPATH = "src"
python -m geometric_estimation.experiments.attitude_stochastic_mpc --output results/attitude-stochastic-mpc
```

The output directory must not already exist. Add `--smoke` and use a
different directory for a two-run check. The results directory records the
frozen configs, software versions, per-trial traces, decision times,
progress, and the generated report.


## Independent verification

From the repository root, using the same locked dependencies:

```powershell
$env:PYTHONPATH = "src"
python -m geometric_estimation.experiments.attitude_stochastic_mpc --output results/attitude-stochastic-mpc-verification
python reports/audit_stochastic_mpc.py --replay results/attitude-stochastic-mpc-verification --output results/attitude-stochastic-mpc-verification/audit.json
```

The replay is separate from the original. The auditor reconstructs the random
inputs from seed, recomputes metrics from the saved trajectories and solver
logs, and checks all 24 pair IDs and the frozen source and input configurations.
It accepts equivalent Git line endings. For three original configuration
files with mixed line endings, the committed manifest records both the original
and LF-normalized SHA-256 hashes. [Line-ending manifest](../results/attitude-stochastic-mpc/input-line-endings.json)
It checks each archive against its own timing and tracking summaries. It does
not require wall-clock timings or resulting trajectories to match bit for bit:
the existing decision deadline can change whether a solution or the fallback
is applied. The replay reuses the frozen cases and does not double the
statistical sample size.


### Verified result (4 December 2026)

All 48 frozen simulations were replayed in 12 minutes 2 seconds. The
independent audit confirmed the 24 matched pairs in each archive, matching
config and recorded source hashes, and regenerated the tracking, settling,
limit and timing metrics from the raw traces and logs.

| Load | Paired hold RMSE change, original (deg) | Paired hold RMSE change, replay (deg) | Replay 95% bootstrap interval (deg) | Replay median solve ms, nominal / scenario | Replay decisions over 50 ms, nominal / scenario |
|---|---:|---:|---:|---:|---:|
| Independent | +0.002592 | +0.001146 | [-0.001040, +0.004484] | 7.17 / 14.07 | 2 / 20 of 7,200 each |
| Constant | -0.000880 | +0.005928 | [-0.026461, +0.041434] | 27.87 / 35.20 | 225 / 892 of 7,200 each |

Positive change means higher error for scenario MPC. Neither original nor
replay showed a clear hold-tracking gain. In both archives and under both
controllers, the settling gate was met in 12/12 independent-load trials and
2/12 constant-load trials; there were no applied torque-limit violations.
Replay and original are not bitwise identical: wall-clock deadline handling
can change fallback choices, and the largest per-trial hold RMSE change was
0.166 deg. This is evidence to keep the nominal controller as the default
for this baseline, not evidence of robustness under a persistent load or a
real-time guarantee. The replay reuses the original seeds.

[Original report](../results/attitude-stochastic-mpc/report.md) |
[Replay report](../results/attitude-stochastic-mpc-verification/report.md) |
[Raw-trace audit](../results/attitude-stochastic-mpc-verification/audit.json)
