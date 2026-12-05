# Final simulation evaluation: Steps 14-16

## Step 14: bottleneck and single change

On the same archived IID and constant/outage measurement and applied-torque logs (3,000 gyro intervals each), five serial replays per arm exclude the first 150 ticks, alternate arm order, and measure prediction plus update. Call-level profiles are separate from unprofiled timings. Before optimization, on the IID log the augmented prediction took 1.05 s profiled, including 0.80 s in augmented_transition (the nine-state transition plus repeated midpoint/Jacobian work). The released and original augmented p95 medians in the first pass were approximately 0.344/0.461 ms (IID) and 0.319/0.462 ms (outage).

The single code change fuses the midpoint state and augmented Jacobian computation in the prediction method. It reuses acceleration geometry, the same midpoint and right Jacobian and the already cached inverse of the fixed inertia. It leaves the equations, covariance process and reset, noise, MPC and fallback policy unchanged. No source of hidden-load truth is supplied to the sensor-only estimator. The original augmented and the released estimators remain available unchanged.

Before checking, the allowed maximum absolute error was fixed at 2e-11 for rotation matrix entries, rate, gyro bias, load, and covariance. The two matched noisy logs and a deterministic outage replay passed; the maximum discrepancy over every observed component and tick was 1.67e-15, and covariance eigenvalues stayed positive. Five post-warm-up p95 measurements each on the IID and outage logs gave original to optimized medians of 0.430 to 0.321 ms and 0.466 to 0.324 ms, respectively (25.5% and 30.5% lower; the optimized run was faster in all ten comparisons). This exceeded the predeclared 5% reduction and 4-of-5 rule in each log. Thus the fused implementation is the frozen candidate; this timing experiment alone is not a release decision.

The archived Step 13 IID arm had 476/4,800 baseline fallbacks and 662/4,800 augmented fallbacks. All were iteration-limit events. Six baseline decisions also crossed 50 ms, but all six already had iteration-limit fallback; the augmented arm had no such overlaps or wall-clock-only fallbacks. Thus the original fallback increase is associated with the solver reaching its iteration cap more often on different estimated-state trajectories, not with more missed deadlines. It is not a causal proof of what individual filter or optimizer operations caused the difference, and speeding up the filter is not assumed to fix it.

- [Before profile](../results/attitude-disturbance-profile-before.json)
- [After profile and equivalence](../results/attitude-disturbance-profile-after.json)
- [Step 14 test record](../reports/attitude-step14-regression.xml)

## Steps 15 and 16: frozen comparison and finish rule

The final protocol freezes the released multiplicative EKF against the optimized sensor-only candidate, without a privileged oracle or changed control law. Eight fresh seeds (945101–945108) in each of the IID, constant and constant-with-slew-outage cases produce 24 counterbalanced pairs. The existing MPC 50 ms decision deadline and all settings are unchanged. One full rerun of the same frozen schedule is permitted only if external infrastructure interrupts the run, in a new output folder with the first attempt preserved. A numerical filter failure and solver fallbacks are scored, not retried. An independent audit reconstructs matched draws, metrics and gates from the traces and reports every scheduled run. The outage hold metric is descriptive rather than a release gate. The accepted project code must pass regression. If any gate fails, close at the existing defaults; if all pass, update and verify the release configuration, then close. No additional optimization round is part of this plan.

Reproduce from the repository root with its verified environment (commands use unused output locations; use existing canonical profile path only to reproduce the exact candidate selection from this evaluation):

~~~powershell
$env:PYTHONPATH='src'
$env:OPENBLAS_NUM_THREADS='1'; $env:OMP_NUM_THREADS='1'; $env:MKL_NUM_THREADS='1'
./.venv/Scripts/python.exe -m geometric_estimation.experiments.profile_attitude_disturbance --output results/gse-profile-repeat-before.json
./.venv/Scripts/python.exe -m geometric_estimation.experiments.profile_attitude_disturbance --optimized --output results/gse-profile-repeat-after.json
./.venv/Scripts/python.exe -m geometric_estimation.experiments.final_attitude_disturbance --output results/gse-final-repeat
~~~

The authoritative audit and report are in [the final result directory](../results/attitude-disturbance-final/). The original audit command is `python -m geometric_estimation.experiments.audit_final_attitude_disturbance --root results/attitude-disturbance-final`; it writes the report and closeout under the supplied root and may also update documentation in the current checkout. For verification, use a disposable checkout and copy the archive to a separate output directory before running the audit. Timing ratios can change with the host and scheduling; same-seed replay verifies implementation and pairing, not new held-out evidence. All findings are limited to the simulated conditions.
