# Milestone 5: exact-state pointing baseline

Milestone 4's local held-out run completed all five conditions with 1,000 paired seeds each, unchanged configuration hashes, and no numerical filter failures. See `results/attitude-ukf/evaluation/{run.json,summary.json}`. This first Milestone 5 slice is simulation-only and uses the true simulated attitude and angular rate. It does not use the filters, a real actuator, or a solver.

## Baseline and protocol

Use the existing analytic 30-degree principal-axis slew over six seconds and 24-second hold. At each 50 ms control tick the simulated actuator clips each body torque component to its configured limit. A constant external disturbance, when present, is added only after clipping and is not supplied to the controller. Compare reference feedforward alone with the same feedforward plus exact-state feedback. The nominal case starts on the reference; the second case adds the fixed initial orientation and rate offsets and small constant disturbance in the saved config.

For body-to-inertial rotations R and R_d, the relative rotation E = R^T R_d maps desired body vectors into current body coordinates by composition. The requested torque is E u_d plus diagonal proportional feedback on the principal rotation vector log(E) and diagonal derivative feedback on E w_d - w. This uses the same short-rotation convention as the existing SO(3) routines. Gains are an inertia-scaled PD heuristic for the local near-rest double-integrator approximation, not a proof of stability under saturation, at a half-turn, or in continuous time. At exact nominal tracking E is identity and both correction terms vanish.

Score principal orientation error at the controller ticks. The settling gate is orientation error no more than 2 degrees by three seconds after the end of the slew, sustained for at least one second on the sampled grid. Report pre-clip saturated requests separately from applied limit violations. Compute effort as the sum of squared applied torque norms times the sample period. The feedback trajectories are regenerated with half the truth integration step as a numerical cross-check.

## First local run

| Scenario | Method | Slew RMSE (deg) | Hold RMSE (deg) | Clipped intervals | Applied violations |
|---|---|---:|---:|---:|---:|
| Nominal | Feedforward | 0 | 0 | 0 | 0 |
| Nominal | Feedback | numerical precision | numerical precision | 0 | 0 |
| Perturbed | Feedforward | 15.081 | 71.707 | 0 | 0 |
| Perturbed | Feedback | 4.303 | 0.137 | 58 | 0 |

The perturbed feedback case was already within the settling band at the end of the slew and stayed within it for the required dwell. Halving the truth step changed the sampled error trace by at most 3.45e-8 degrees. This is a two-case deterministic baseline, not a robustness or real-time guarantee. The exact nominal tracking is expected because the initial state and model match the reference.

From the prepared environment, use an unused output directory:

```powershell
.\.venv\Scripts\python.exe -m pytest tests/test_attitude_pointing.py -q
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_pointing --output results/my-pointing-baseline
```

The local run is in `results/attitude-pointing-baseline/`; it retains the configuration, summary, and state and input traces. Next compare this baseline against constrained nominal MPC, with the same reference, simulated true state, and actuator limits. Document solver settings, timing and a deliberate fallback test before closing Milestone 5. Estimated-state control remains outside this slice.
