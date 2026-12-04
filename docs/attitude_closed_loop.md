# Milestone 6 — estimated-state feedback

Use the existing 30-degree slew-and-hold, 24-step constrained MPC, actuator, and PD fallback. Only the state supplied to the controller changes: exact simulated state, multiplicative EKF, or manifold UKF. MPC and filters retain the prior milestones' settings. The coordinate EKF and stochastic MPC are outside this pilot.

The simulator propagates under the previous applied torque to each 100 Hz gyro tick. It generates current measurements from that run's own trajectory; orientation arrives at 5 Hz outside the outage. The estimator predicts using only the previous applied torque, updates from the readings, and supplies its posterior to MPC at 20 Hz. The same state goes to the PD fallback. Plant disturbance and realized gyro bias are available only for simulation or scoring, never to the estimator. All methods share initial state and exogenous random draws within each case. Configured bias mismatch scales only true bias increments, not estimator tuning.

The cases share one fresh seed and perturbed initial state: nominal sensors, orientation outage on [2,4) seconds, and tenfold true gyro-bias drift. This is a paired diagnostic, not a multi-seed inference. Compare slew and hold pointing errors, settling, control effort and applied-limit violations, as well as estimation error and solver fallback. Outage recovery requires a continuous half-second on the sampled grid within the configured error band. Solver timing is observational on the simulation machine.

The local artifacts are in `results/attitude-closed-loop-pilot/`. They include the configuration, summary, per-tick solver status, and each run's sensor, truth, and command traces. Missing orientation slots have a false availability mask and are not assimilated. Tests check the measurement convention, outage boundary, dependence on each run's own trajectory, and prediction with the clipped rather than requested torque.

Reproduce with the prepared environment and a fresh output directory:

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.\.venv\Scripts\python.exe -m pytest tests/test_attitude_closed_loop.py -q
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_closed_loop --output results/my-closed-loop-pilot
```

## First-run results

| Case | Hold pointing RMSE, exact / EKF / UKF (deg) | Solver fallbacks, exact / EKF / UKF |
|---|---:|---:|
| Nominal sensors | 0.551 / 0.606 / 0.606 | 0 / 31 / 31 |
| Slew orientation outage | 0.551 / 0.332 / 0.332 | 0 / 28 / 28 |
| Tenfold true bias drift | 0.551 / 0.694 / 0.694 | 0 / 40 / 40 |

All nine 30-second runs met the pilot's settling gate with no estimator failures or applied torque-limit violations. Each completed 600 controller decisions. All observed fallbacks were solver iteration-limit events, not filter failures. Both estimators returned to their error band 0.40 seconds after orientation readings resumed; the controlled plant's separate pointing recovery was 3.22 seconds after the same event in both estimated runs. The lower hold RMS in that outage realization does not establish an outage benefit; the closed-loop paths and fallback timing differ. The largest observed hold RMSE difference between filters was less than 0.00008 degrees. With bias mismatch their final pointing error rose from 0.181 to 0.675 degrees in this realization.

The full suite passed 157 tests at the end of the pilot. The one-seed pilot established the comparison setup for the held-out evaluation.


## Held-out evaluation (completed 4 December 2026)

The serial evaluation used eight new seeds (941200–941207) and repeated the three pilot scenarios for all three state inputs. All 72 runs met the settling gate, with no estimator failures or applied torque-limit violations. Configuration hashes matched the saved run, and the controller, filter and scenario configurations matched the pilot.

| Scenario | Hold RMSE, exact / EKF / UKF (deg) | Fallbacks out of 4800 decisions, exact / EKF / UKF |
|---|---:|---:|
| Nominal sensors | 0.5724 / 0.7432 / 0.7432 | 5 / 444 / 439 |
| Orientation outage during slew | 0.5724 / 0.8145 / 0.8145 | 5 / 447 / 447 |
| Tenfold true bias drift | 0.5724 / 1.0260 / 1.0255 | 5 / 473 / 443 |

The largest absolute paired mean UKF-minus-EKF difference in hold RMSE was 0.00044 degrees (bias mismatch; pointwise 95% t interval [-0.00151, 0.00063] degrees). Each of the three pointwise intervals fit inside the predeclared +/-0.01 degree practical margin for this benchmark. With bias mismatch, the EKF hold RMSE exceeded exact-state MPC by 0.454 degrees (paired 95% interval [0.181, 0.726]); the nominal and outage exact-vs-EKF intervals included zero. Both estimated-state methods regained the estimator error band 0.825 seconds after orientation returned on average. Physical pointing recovery is separate and took 3.454 seconds on average in those estimated-state runs.

All fallbacks were iteration-limit events. Estimated-state feedback fell back on 9.14–9.85% of decisions per configuration, versus 0.10% for exact-state feedback. Three estimated-state solver decisions also exceeded 50 ms, and all three were already classified as iteration-limit fallbacks. The exact-state trajectory is reused in interpretation, not pooled as independent across scenarios. This is evidence for one simulated maneuver and eight seeds, not a controller robustness or real-time guarantee. The multiplicative EKF remains the simpler choice given the measured near-tie. Solver convergence and mismatch sensitivity are worth treating as separate problems.

The run archive includes paired estimates, per-trial records and first-seed traces. Reproduce from the installed checkout with single-thread BLAS and a fresh output folder. [Run archive](../results/attitude-closed-loop-evaluation/) · [Project report](../reports/project_report.md)

```powershell
python -m pip install -r requirements-mpc.txt
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_closed_loop_evaluation --output results/my-closed-loop-evaluation
```
