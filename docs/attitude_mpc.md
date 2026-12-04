# Milestone 5: nominal exact-state MPC

This simulation compares the torque-limited [PD baseline](attitude_pointing_baseline.md) against nonlinear model predictive control using the same exact simulated state, initial conditions, reference, actuator limits, and disturbance. Nominal and perturbed are deterministic pilot cases, not a held-out or hardware evaluation.

## Predictor and optimization

Use 24 control intervals (1.20 s) at 50 ms each. The single-shooting predictor uses the rigid-body rate equation with an explicit midpoint step. It advances rotation by the Cayley transform of the midpoint angular increment, while the plant uses the established, finer exponential integrator. For a skew-symmetric matrix A, the commutation of I+A and I-A and A^T=-A give C(A)^T C(A)=I; continuity from C(0)=I gives determinant +1. For small increments this update matches the rotation exponential through quadratic order. The optimizer does not use the actual disturbance or any estimator.

The attitude stage cost uses half the squared Frobenius distance between rotations. For relative principal angle theta this equals 2(1-cos(theta)), by expanding the matrix norm and using the rotation trace. It is smooth at 180 degrees, where its angular derivative is zero, so it is not a global convergence certificate. Desired angular rate is expressed in the predicted body frame via R^T R_desired. Penalize rate error and torque deviation from reference feedforward. Stage and terminal weights, hard componentwise actuator bounds, tolerances, and the iteration limit are frozen in `configs/attitude_mpc.json` for repeating this pilot.

CasADi 3.7.2 SQP with QRQP uses the shifted previous feasible result, or the reference torque sequence after a failure. On a non-success status, invalid solution, or decision exceeding 50 ms, clear the warm start and request PD torque. The same simulated actuator clips this request. The timing check is retrospective: it discards late solutions but does not preempt a running solve or guarantee a real-time deadline. A zero-iteration copy of the actual solver with a nonstationary feasible seed is used only at tick 2 in the deliberate failure run.

## Results

| Case | Controller | Slew RMSE (deg) | Hold RMSE (deg) | Settling after slew (s) | Terminal error (deg) | Effort (N^2 m^2 s) |
|---|---|---:|---:|---:|---:|---:|
| Nominal | PD | numerical precision | numerical precision | 0 | numerical precision | 0.07015 |
| Nominal | MPC | 0.0000143 | 0.000000070 | 0 | 0.000000052 | 0.07015 |
| Perturbed | PD | 4.303 | 0.137 | 0 | 0.127 | 0.08346 |
| Perturbed | MPC | 4.411 | 0.993 | 1.85 | 0.0183 | 0.16829 |

Both ordinary MPC runs had 600 successful solves, no fallback, and no applied torque violations. The injected run triggered exactly one `Maximum_Iterations_Exceeded` result, used PD for that tick (the actuator clipped the request), and resumed successful solves on the following ticks. No applied-limit violations occurred. Perturbed ordinary MPC solve time was 7.85 ms median, 20.02 ms p99 and 24.63 ms maximum on the Windows laptop. Full decision time, including horizon preparation and candidate extraction but excluding simulation and I/O, was 7.89 ms median, 20.07 ms p99 and 24.67 ms maximum. No decision exceeded 50 ms in these runs. Timing is specific to this pilot machine and load.

The original 16-step, rate-weight-6 trial (local `results/attitude-mpc/`) missed the 3 s settling criterion on the perturbed case (3.45 s). The final comparison used that same perturbed trajectory to select the revised settings, so its numbers are tuning-pilot evidence. PD remained better on hold RMS error, settling, and effort in that comparison; MPC had lower terminal error. These runs do not establish general superiority. Keep the PD baseline in the next comparison and use fresh perturbations before drawing a broader conclusion.

## Reproduce

Use the prepared project environment and a fresh output folder:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-mpc.txt
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_mpc --output results/my-attitude-mpc
.\.venv\Scripts\python.exe -m pytest -q
```

The full local suite passed 155 tests. The result folder contains per-tick solver status and timing, truth and torque traces, and summary metrics. Stochastic MPC, estimated-state feedback, and end-to-end latency are outside Milestone 5.
