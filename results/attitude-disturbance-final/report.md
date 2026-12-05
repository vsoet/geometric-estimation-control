# Final GSE simulation results

**Decision (5 December 2026): close the simulation project with the released multiplicative extended Kalman filter (EKF) and nominal model predictive controller (MPC).** The optimized disturbance-estimating EKF improves pointing markedly under the tested constant loads, including an orientation outage, but does not meet the predeclared fallback and filter-latency limits in all scenarios. It is not a new default.

## Final held-out evaluation

Eight fresh seeds (945101–945108) were used in each of three load conditions. Each seed and condition paired the released EKF and the optimized sensor-only disturbance EKF on the same initial conditions and exogenous draws, with counterbalanced execution order. Observations were generated from each controller's own simulated trajectory. Both arms used the same nominal MPC, proportional–derivative fallback and 50 ms solver deadline. No true disturbance signal was supplied to either filter. The audit verified all **48 runs (24 matched pairs)**; the accepted code passed **165 regression tests**. No run violated applied torque limits.

| Condition | Mean hold RMSE, released → candidate | Paired difference, descriptive 95% bootstrap interval | Settled, released → candidate | Fallback rate, released → candidate | Filter p95 (ms) | Solver p95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| Independent interval loads | 0.773° → 0.630° | −0.143° [−0.215°, −0.066°] | 8/8 → 8/8 | 10.06% → 14.90% | 0.374 → 0.439 | 23.61 → 25.67 |
| Constant body load | 9.309° → 0.703° | −8.606° [−9.843°, −7.459°] | 1/8 → 8/8 | 59.98% → 39.98% | 0.390 → 0.447 | 41.28 → 36.83 |
| Constant load with orientation outage | 9.602° → 0.842° | −8.760° [−10.445°, −7.241°] | 1/8 → 8/8 | 49.65% → 30.67% | 0.384 → 0.460 | 41.39 → 36.61 |

Latency entries are medians of per-trial 95th percentiles. Bootstrap intervals describe eight paired trials per scenario; they are not deployment guarantees. Under outage, the hold-error change is descriptive, not a release gate.

| Condition | Complete | Hold error | Settling | Applied torque | Fallback | Filter latency | Solver latency |
|---|---|---|---|---|---|---|---|
| Independent | Pass | Pass | Pass | Pass | **Fail** | **Fail** | Pass |
| Constant | Pass | Pass | Pass | Pass | Pass | Pass | Pass |
| Constant + outage | Pass | Not scored | Pass | Pass | Pass | **Fail** | Pass |

Promotion required a constant-load RMSE improvement of at least 0.25°, no independent-load degradation greater than 0.10°, all pairs complete, no fewer runs settling, zero candidate torque-limit violations, no increase in fallback greater than 2 percentage points, and latency ratios no greater than 1.15 for either filter or solver in each scenario. The independent-load fallback increase was **4.83 percentage points**, with **483 vs. 715 iteration-limit fallbacks** and zero deadline-only fallbacks in both arms. Filter p95 rose **17.5%** under independent loads and **19.9%** under outage, both above the 15% limit. It rose 14.4% under constant load without outage, within the limit. All solver-latency gates passed.

## How the project reached this test

- The [torus benchmark](../torus-stress/report.md) found a large benefit from wrapping angular residuals; full over diagonal covariance did not clear the practical threshold in the tested stress conditions.
- On the simulated rigid body, the [held-out attitude and closed-loop benchmarks](../../reports/project_report.md) justified retaining the multiplicative EKF over the more expensive manifold UKF. The [scenario MPC experiment](../../docs/attitude_stochastic_mpc.md) did not improve hold tracking reliably and increased solve time, so nominal MPC remained the comparison baseline.
- Steps 8–10 separated estimator sensitivity from the solver deadline. On the constant-load diagnosis, exact-state feedback settled in 12/12 cases with either controller, while the original EKF settled in 1/12 with PD and 2/12 with nominal MPC. Removing the deadline-only fallback did not change tracking. Feeding true disturbance to the EKF as a diagnostic reduced mean hold error from 8.67° to 0.79° in a separate held-out comparison. A tenfold bias random-walk retune worsened hold tracking. The oracle result did not establish that the load could be estimated from sensors.
- Steps 11–13 found that repeated orientation fixes helped distinguish persistent load from gyro bias, while an outage weakened that separation. A slow sensor-only disturbance state substantially improved constant-load tracking on fresh seeds but missed timing and fallback gates. The 88-run development-and-evaluation archive was audited.
- Step 14 fused duplicate computations in the candidate prediction without changing the estimator equations. Three equivalence replays passed (maximum component difference 1.67 × 10⁻¹⁵ against a 2 × 10⁻¹¹ tolerance). Against the **original augmented estimator**, p95 fell 25.5% and 30.5% on two fixed replay logs. The table above is the separate release comparison against the **released, unaugmented EKF**.
- Steps 15–16 ran the single frozen evaluation above. The preregistered stop rule retained the defaults if any gate failed; no further tuning or selective rerun was performed.

## Evidence and scope

[Per-run metrics (CSV)](trials.csv) include matching-input hashes, hold error, settling, fallbacks and timing. [Machine-readable aggregate and gate results](summary.json) and the [audit verdict](audit.json) accompany the table. The original raw trajectories and full audit inputs are not included in this publication. The existing [release instructions](../../README.md#reproduce-the-attitude-release) reproduce the earlier baseline benchmark, not this final comparison. These findings cover an idealized, simulated rigid body under the specified maneuvers, loads and sensing schedules; there was no hardware validation or real-time guarantee.
