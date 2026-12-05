# Persistent-load follow-up: estimator sensitivity (Steps 9 and 10)

See the [Step 8 diagnosis](attitude_persistent_load_diagnosis.md) for the reason to test the estimator before adding another optimizer formulation. This is an idealized rigid-body simulation, not a hardware or operational validation.

## Protocol

Use the archived pointing reference, sensors, actuator limits, multiplicative EKF and nominal MPC. Paired simulations start at the same pose/rate and share each seed's bias, gyro/orientation noise, sampling mask and disturbance draws. Sensor readings are regenerated from the trajectory of each arm; identical measurement noise does not imply identical observations in a feedback system.

The plant advances according to `J w_dot = u + d - w × (J w)`. The baseline predictor sees the saturated command `u` only. The **known-load oracle** changes just the EKF's prediction input to `u + d`, with the load from the same simulation interval, including every sub-interval gyro prediction. It leaves the measurement law, process covariance, control law and plant unchanged. This is a privileged-information probe, not an implementable load estimator. The **bias RW ×10** arm leaves the input unchanged and increases only the assumed gyro-bias increment standard deviation. The model's bias process covariance is therefore ×100; the truth's bias stream is unchanged. This is a deliberately large, fixed sensitivity perturbation, not a tuning sweep or a test of every bias model.

Development sanity checks use 943001–943002. The evaluation uses disjoint fresh seeds 943101–943108. Both groups use independent interval loads and constant body loads with the archived componentwise uniform half-width. Each seed gets three matched arms with the wall-deadline fallback disabled for attribution, keeping the same iteration/failure policy. In the held-out set the baseline and bias arm are also paired under the original deadline policy. Total: 12 development runs plus 80 held-out runs. Within-seed order is reversed on alternating seeds. The same development change is carried into holdout without data-driven retuning.

The deployable-input bias adjustment passes only if **both** held-out policies show at least a 0.25° decrease in mean paired constant-load hold RMSE and no more than a 0.10° increase for independent loads. Each law/policy requires all eight matched results, no added settling loss or torque violations and no more than +2 percentage points mean fallback rate. Added filter p95 is capped at 15%, using the median of per-trial p95s of time spent in EKF predict plus update after the first sensor tick; the same cap applies to solver p95 for the deadline-policy comparison only. Medians/p95s and wall-triggered fallback can vary with machine load; they are not deterministic success criteria for reproducing individual trajectories. Settling uses the original gate. The percentage/failure/hold gates are practical screens for this pilot, not significance tests. The descriptive paired bootstrap intervals use only eight holdout seeds per law, so they are not strong guarantees.

## Reproduce

From the repository root, using the release environment and a new output directory:

~~~powershell
$env:PYTHONPATH = (Resolve-Path src).Path
python -m geometric_estimation.experiments.attitude_load_sensitivity --output results/attitude-load-sensitivity-replay
python -m geometric_estimation.experiments.audit_attitude_load_sensitivity results/attitude-load-sensitivity-replay
python -m pytest -q --basetemp .tmp/gse-step9-test-replay
~~~

The [artifact packet](../results/attitude-load-sensitivity/) contains the protocol, per-trial metrics, summaries and audit output. The commands above regenerate the raw trajectories and controller logs. Repeat simulation should closely agree in trajectory quantities for the untimed diagnostic with the same software stack. For the wall-clock policy, rerun on an idle machine and treat deadline-dependent trajectory changes as real policy effects, not exact-reference mismatches. Do not replace the existing result directory on rerun.

## Verified results

The [result note](../results/attitude-load-sensitivity/report.md) contains the held-out tracking, settling, fallback and timing measurements, interpretation and default decision.
