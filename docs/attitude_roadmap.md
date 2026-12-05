# Roadmap for 3D attitude estimation and closed-loop pointing

As of 5 December 2026, the published portfolio release and the local evaluation of the sensor-only disturbance EKF are complete. The [active working plan](#active-working-plan) defines one final optimization pass, one fresh paired evaluation, and the decision that closes the project. See [current project status](status.md) and the [original brief](../../Geometric_Estimation_Project_Brief.md).

## Common pilot scenario

Start with a single rigid body and idealized body torques. Estimate orientation $R$, body-frame angular velocity $\omega$, and gyro bias $b_g$, for nine intrinsic state dimensions. Use the same body-to-inertial rotation convention as the existing model notes. The gyro measures $\omega+b_g$ with additive noise, and an intermittent orientation sensor provides a noisy rotation. Feed the saturated torque command into the filter’s prediction model. Apply hidden disturbance torque only to simulated truth.

Proposed pilot settings are a 30-second run, gyro at 100 Hz, orientation measurements at 5 Hz, and control at 20 Hz. Use a smooth 30-degree rest-to-rest slew over six seconds, followed by a hold. Exercise one outage during a slew and another during a hold in separate scenarios. Choose inertia, torque limits, sensor noise, initialization, and disturbance magnitudes during the pilot, with units and rationale recorded. Before freezing the benchmark, confirm that the nominal reference is feasible under the actuator model and that the evaluated cases expose both informative successes and failures. These settings are starting values, not measured performance or requirements from a spacecraft mission.

## Milestones and acceptance criteria

| Milestone | Deliverable | Acceptance evidence |
|---|---|---|
| **1. Rigid-body truth simulator** | Torque-driven attitude and rate dynamics, sampled actuator limits, disturbance inputs, and a seeded runner that saves the full truth trajectory. Start with the existing rotation exponential. | Verify constant body rate against the analytic rotation trajectory, using a physically consistent case such as torque-free rotation about a principal axis. Check rotation orthogonality and determinant, and torque-free inertial angular momentum. Run step refinement on a time-varying torque case. Record tolerances and show that further truth refinement changes the headline error metrics by less than the benchmark’s declared numerical error budget. |
| **2. Sensors and replay** | Asynchronous gyro and orientation measurements, discrete bias drift, reproducible outages, and saved sensor logs that every estimator can replay. | Check time and frame conventions on known trajectories, including simultaneous sensor ticks and the first tick after an outage. Verify noise-free measurement identities and exact same-environment replay. Explain which states the gyro and intermittent orientation observations distinguish under the chosen motions. Document the limits of that analysis. |
| **3. Attitude EKF baselines** | A coordinate EKF with a named chart and explicit chart-boundary handling, plus a multiplicative or error-state EKF as the strong baseline. | Derive prediction and measurement Jacobians and the covariance reset where required. Compare Jacobians against independent finite differences in valid charts. Check common physical initialization, noise-free behavior, small-error behavior, and covariance symmetry and positive definiteness. Save the reason and time of any numerical failure. |
| **4. Manifold UKF and estimator benchmark** | A manifold UKF with documented retraction, sigma points, mean calculation, and covariance coordinates. Compare the three filters on identical saved data. | Run a pilot, freeze metrics, thresholds, tuning and seeds, then evaluate nominal noise, larger initial error, outages, and bias mismatch. Report attitude, rate and bias errors, outage recovery, local covariance coverage, and failures. Use 1,000 paired trials per headline estimation condition as the target. Report actual counts and trial-level uncertainty. |
| **5. Exact-state pointing baseline and nominal MPC** | A simple torque-limited attitude controller, followed by nominal MPC on the same reference and actuator model. Validate both with simulated truth supplied as the state. | Verify nominal tracking and torque feasibility against frozen criteria. Check that the solver handles saturation and that a deliberately failed solve triggers the documented fallback. Record solver settings, runtime, and applied commands. Attribute differences between controllers using runs with the same exact-state information. |
| **6. Estimated-state pointing demo** | Close the loop with the strong EKF and the manifold UKF, holding the MPC formulation fixed. Add the coordinate filter as a closed-loop comparison if it can run meaningfully on the declared scenario. | Compare exact-state MPC with each estimated-state MPC to measure the effect of limited state information. Compare estimators under the same MPC to measure the effect of estimator choice. Share initial conditions and exogenous noise and disturbance draws. Generate sensor readings from each run’s own trajectory. Publish nominal, outage, and model-mismatch cases, including at least one informative recovery or failure case. |
| **7. Reproducible release** | One documented command for the pointing demo, one for the frozen benchmark, and a short report with plots, configurations, and numerical tables. | Verify installation and the quick demo from a clean environment. Recreate the headline figures from saved results. Record software versions, hardware, and timing boundaries. A reader can trace each reported number to a configuration and result file. |

## Measures to freeze before final runs

- **Estimation.** Use principal rotation-angle error and report attitude RMSE, tail error, angular-rate and bias error, and uncertainty coverage in the specified error coordinates. Define recovery as the first time error returns to a declared band and stays there for a declared dwell time. Report runs that fail to recover.
- **Pointing.** Report tracking RMSE over the slew, settling time, and hold-phase pointing error. A provisional nominal success criterion is to settle within 2 degrees of the target within 3 seconds of the end of the slew and remain within 2 degrees for at least 1 second. Treat this as a project threshold, revise it with physical justification during the pilot if needed, and freeze it before final evaluation. Define how numerical failures contribute to headline metrics.
- **Actuation and optimization.** Report applied torque, time at saturation, and control effort using a stated discrete approximation to the integral of squared torque. Track input-limit violations, optimization failures, fallback use, and missed control deadlines separately.
- **Timing.** Measure warmed-up serial filter prediction and update, MPC solve, and total loop time separately. Report median, p95, and p99 latency on named hardware. The sub-millisecond filter update is an optimization target after measurement and profiling.
- **Comparisons.** State in advance what difference in pointing error or recovery time would matter for the demo. Use paired trial summaries and report uncertainty alongside observed effects. Closed-loop runs may use a smaller predeclared sample than the estimator-only benchmark. Report the actual sample sizes for each condition.

## Release boundary and extensions

Milestones 1–7 complete the **simulation-based 3D estimation and nominal pointing release**. The main deliverable is a defensible comparison of estimator performance and its consequences for pointing. Comparable performance between two estimators can be a useful result when the experiment is precise enough to constrain the difference.

The **stochastic-control extension** compared shared-input scenario MPC with nominal MPC on 24 matched pairs. The scenario method took longer to solve and produced no clear hold-error improvement. Under constant loads, each controller met the settling gate in 2 of 12 trials in both the original evaluation and the audit replay. The replay reused the frozen cases. [Stochastic comparison and verification](attitude_stochastic_mpc.md#verified-result-4-december-2026)

Three optional branches can follow the core release:

- **Invariant filtering.** Derive the invariant error for the selected model, check how bias augmentation and the measurement model affect the relevant hypotheses, and add an IEKF on the full model or a clearly documented subcase. [Barrau and Bonnabel](https://arxiv.org/abs/1410.1465)
- **Hardware-oriented validation.** Use a benchtop test or an independently checkable sensor replay to examine which assumptions survive contact with real measurements. Document which aspects of pointing or estimation the setup can verify.
- **Robotics application or performance.** Extend the project to an encoder-equipped articulated mechanism, or profile the current implementation and accelerate the measured bottleneck with one backend. Use reference agreement as the acceptance check for optimized code.

## Closeout of Steps 8–10

- **Step 8, persistent-load diagnosis.** Across 72 archived-load simulations, exact-state feedback settled in all 12 cases per controller and policy. EKF feedback settled in 1/12 with PD and 2/12 with nominal MPC. Removing deadline-only fallback left tracking and settling unchanged in the paired comparisons. This points to state estimation under load as the priority for the tested cases. [Diagnosis and traces](attitude_persistent_load_diagnosis.md)
- **Step 9, estimator sensitivity.** In eight fresh constant-load diagnostic pairs, providing the true load to the EKF predictor reduced mean hold RMSE from 8.666° to 0.788° and increased settling from 4/8 to 8/8. Increasing the assumed gyro-bias random-walk standard deviation tenfold increased hold RMSE to 11.579° and reduced settling to 3/8 in both policies. The known-load arm used privileged simulation truth and establishes the value of correcting that model input in this experiment. Estimating the load from sensors is the next question. [Protocol](attitude_load_sensitivity.md) · [Verified results](../results/attitude-load-sensitivity/report.md)
- **Step 10, closeout.** The trace audit verified all 92 scheduled runs, including development runs, and the regression record reports 163 passing tests. The bias adjustment failed the screening gates. The multiplicative EKF and nominal MPC remain the release defaults. [Trace audit](../results/attitude-load-sensitivity/audit.json) · [Closeout](../results/attitude-load-sensitivity/closeout.json)

## Steps 11-13: frozen working plan

| Step | Work | Acceptance evidence |
|---|---|---|
| **11. Check what the sensors can distinguish** | Treat an unknown constant body torque as three additional coordinates over a declared analysis window. Derive the sampled input-to-observation sensitivities for the augmented deterministic model, with initial angular velocity and gyro bias also unknown. Use applied torque and actual gyro/orientation schedules. Compare slew, hold, and outage windows separately. | Document the assumptions that distinguish a constant torque and the bias model from freely varying hidden paths. Validate the derivatives against independent finite differences. Report ranks, weak directions and singular values with stated scaling and window lengths. If a configuration is poorly conditioned, identify the unresolved combinations and test what an additional orientation fix or a different maneuver could resolve. |
| **12. Pilot a sensor-only disturbance estimate** | If Step 11 supports a well-conditioned case, prototype one candidate, such as an augmented multiplicative EKF with a constant or slowly varying torque state. Tune on a new development split. Keep the existing controller fixed and compare the baseline, the candidate and the known-load oracle using matched inputs and self-generated sensor trajectories. | The candidate receives only measurements and applied commands. Verify the zero-load and known synthetic-load cases, covariance handling, and verified torque and bias scoring. Report torque recovery, attitude and bias errors, and pointing recovery. Freeze candidate settings and evaluation criteria before fresh-seed runs. |
| **13. Evaluate and decide whether to release it** | Use fresh paired independent-load and constant-load trials, including the original deadline policy. Add an outage condition if the pilot shows that orientation gaps materially affect identifiability. Use the Step 9 practical gates as a starting proposal and predeclare any changes. | Report paired hold RMSE, settling counts, applied torque violations, fallbacks, and filter and solver tail latency. Include exact denominators and trial-level uncertainty. Archive inputs, traces and verification output. Retain the frozen defaults until the candidate passes the declared screen. Publish a scoped result even if the candidate fails. |

The work started with **Step 11**. Its first deliverable is a short mathematical note and an independently checked numerical sensitivity table. The existing [sensor analysis](attitude_sensors.md) supplies the fixed-input starting point and an example of ambiguity when hidden paths vary freely. The known-load oracle supplies a diagnostic reference for Step 12. A second stochastic MPC design or solver change becomes a separate follow-up if new evidence identifies a planning or solver bottleneck.


## Closeout of Steps 11-13

- [Observability and estimator note](attitude_disturbance_identifiability.md).
- [Verified held-out results](../results/attitude-disturbance-extension/report.md). Failed one or more gates. Retain the released EKF and nominal MPC defaults.

## Frozen final working plan

The augmented EKF brought constant-load hold RMSE from about 10° to 0.76° and settling from 0/8 to 8/8 in the held-out simulations. It missed the filter timing and independent-load fallback gates. Use the [Step 13 results](../results/attitude-disturbance-extension/report.md) as the reference for this final pass.

### Step 14. One final optimization pass

Profile the baseline and augmented EKF on identical saved measurement and command logs after warm-up. Inspect the archived independent-load solver traces and classify iteration-limit and wall-clock events separately. Use those traces to explain the fallback increase alongside the filter profile.

Choose **one implementation change** based on the measured filter bottleneck. Keep the estimator equations, noise settings, MPC, and fallback policy fixed. Check numerical agreement with the original augmented filter for attitude, rate, bias, torque and covariance on deterministic and noisy replay, including an outage. Freeze tolerances before checking and run the regression suite. Record the before-and-after profile. If the change fails correctness or gives no repeatable speed benefit, revert it and freeze the original augmented filter as the candidate for Step 15.

### Step 15. One fresh paired evaluation

Freeze the baseline and candidate revisions, configurations, new seed list, arm order, metrics and gates before opening evaluation results. Run **eight fresh matched seeds** in each of three scenarios: independent interval loads, constant body loads, and constant body loads with the existing orientation outage. This gives **24 pairs and 48 scored runs**. Compare the released EKF and the frozen sensor-only candidate with identical MPC and the original wall-clock deadline. Share initial conditions and exogenous draws by pair, and generate measurements from each arm's own trajectory. Counterbalance execution order on the same recorded hardware and software environment.

Report paired differences and descriptive uncertainty by scenario, with exact counts including failures. For latency, use the median across trials of the per-trial p95, separately for filter and solver, with the Step 13 timing boundaries. Record iteration-limit and deadline fallbacks separately and apply the following practical release gates.

| Gate | Requirement to promote the candidate |
|---|---|
| Completion | All eight matched pairs complete in each scenario. |
| Hold pointing error | Mean paired hold RMSE drops by at least 0.25° with constant loads without an outage. Under independent loads, mean paired hold RMSE rises by at most 0.10°. Report the outage effect separately. |
| Settling and applied torque | In each scenario the candidate meets the frozen settling criterion in at least as many runs as the baseline, with zero applied torque-limit violations. Report individual paired settling losses. |
| Fallback | The mean per-run fallback rate rises by at most 2 percentage points in each scenario. |
| Latency | The candidate-to-baseline p95 ratio is at most 1.15 for the filter and at most 1.15 for the solver in each scenario. |

### Step 16. Close the project

- **All gates pass and verification succeeds.** Promote the candidate, document the released configuration and measured trade-offs, and close the follow-up.
- **Any gate fails.** Close the follow-up with the current release defaults and publish the verified result and failed gates in the project report.

Closeout requires a passing regression record for the accepted code, the frozen protocol and configs, raw trace audit, paired metrics, a gate-by-gate decision, and reproduction commands. Predeclare any rule for repeating a run interrupted by infrastructure. A replay on the same seeds is a verification check. The final evaluation ends this workstream. A new estimator, controller or hardware study can be scoped as a separate project.


## Final closeout of Steps 14-16

Simulation research is closed at the frozen evaluation. No further tuning cycle is included. Failed one or more gates. Retain the released EKF and nominal MPC defaults.

- [Profile and reproduction](attitude_disturbance_final.md).
- [Final gate-by-gate report](../results/attitude-disturbance-final/report.md).
