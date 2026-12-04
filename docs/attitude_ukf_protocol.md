# Frozen attitude estimator benchmark

The trial is one complete 30 s motion. The primary contrast is UKF minus multiplicative EKF in mean trial attitude RMSE. The coordinate EKF provides a second baseline. The sign convention for every paired difference is first filter minus second filter. [Configuration](../configs/attitude_ukf_benchmark.json)

## Pilot and frozen design

Pilot seeds 120400–120407 exercised every condition on the verified 30° slew followed by a hold. The largest change was in local covariance coverage when the true bias drift was multiplied by ten. All 120 pilot filter runs completed. The eight seeds took 26.15 s on eight workers during a concurrent replay of the archived logs. A linear projection gives about 55 minutes for 1,000 seeds on that setup. The planned held-out evaluation uses **all 1,000 seeds 712400–713399** in every condition. No pilot seed enters its estimates. [Pilot rows and summary](../results/attitude-ukf/pilot/)

Each trial uses the same certified, disturbance-free slew truth and applied torque history. The experimental population varies initial gyro bias, bias increments, gyro noise and orientation noise under the existing sensor model. The large-initialization case also varies a rotation axis. Each trial uses PCG64 with a separate SeedSequence key for each stream. Interpretation as independent Monte Carlo realizations assumes these pseudorandom streams approximate independent draws. Motion and forcing are conditioned upon. The six historical replays separately cover the disturbed three-axis motion.

| Condition | Change from nominal |
|---|---|
| Nominal | Original prior, gyro and orientation schedules, original sensor law |
| Large initial error | Set the prior rotation to the true initial attitude times a 60° right rotation about a normalized standard Gaussian 3-vector, stream 4. All three estimators receive this same prior, with unchanged covariance. Rotational invariance of the Gaussian density makes this axis uniform on the sphere. |
| Slew outage | Remove orientation observations on [2,4) s |
| Hold outage | Remove orientation observations on [12,14) s |
| Bias mismatch | Multiply the true per-gyro-tick bias-increment standard deviation by ten. Leave the initial bias and all filter settings unchanged. |

Across conditions a seed reuses the same primitive draws, including the orientation errors outside an outage. Nominal and large initialization share the same archive. Each method receives identical saved-and-reloaded measurements, torque commands, event ordering, physical prior covariance and noise tuning for its condition. Truth and realized bias enter scoring only, apart from construction of the prescribed initial error before replay. The archived log digest identifies the exact observations. The optional `--keep-logs` retains the generated archives.

## Endpoints and uncertainty

At all 3,001 posterior gyro ticks including zero, compute the principal relative angle, body-rate and bias error norms. Calculate each run's root mean square for all three norms, and attitude p95 and maximum. The headline attitude RMSE is in degrees. A numerically failed filter is charged 180° for its entire run, the maximum principal angle. Each failure records stage, time and reason. Secondary error and coverage metrics use completed runs, with their denominators recorded. The local nine-state ellipsoid uses the 95th percentile of the chi-squared law with nine degrees of freedom. Under a centered Gaussian error with the stated covariance, whitening produces nine independent unit normals and the sum of their squares has that law by definition. Actual coverage and mean NEES are descriptive model checks.

Outage recovery starts at the first returned orientation reading (4 or 14 s). Find the first gyro tick from that point at which attitude error is at most 0.5° for **every** sampled tick up to and including 0.50 s later. Record its start time relative to return, giving zero for immediate sustained recovery. A numerical failure or absence of a full qualifying dwell counts as unrecovered. For paired mean recovery charge these cases the remaining horizon, 26 or 16 s. This measures sustained recovery on the observed grid. Thresholds for a difference worth following up in this demo are 0.01° mean attitude RMSE and 0.10 s mean capped recovery. They are project decisions.

For each metric form one value per trial and filter, subtract within seed, then average over seeds. The reported two-sided pointwise interval is the sample mean plus or minus the 0.975 Student quantile on $n-1$ degrees of freedom times the sample standard deviation divided by $\sqrt n$. For independent identically distributed values with finite nonzero variance, the CLT, consistent sample variance and Slutsky's theorem give an asymptotic standard normal pivot, and the Student quantile converges to its normal counterpart. Under Gaussian trial differences the pivot has the exact Student law. At zero observed sample variance the computed interval collapses and supplies no assurance against unseen rare events. Intervals for individual cells are approximate, without a simultaneous coverage guarantee. Temporal autocorrelation and common random numbers across conditions preclude treating ticks or conditions as independent replicates. With zero observed failures, the exact one-sided 95% binomial upper bound for a method and condition solves $(1-p)^n=0.05$. Descriptive comparisons to a practical margin refer to the reported cell and interval.

## Timing and reproducibility

Measure warmed serial, single-BLAS-thread prediction, gyro-only update, joint update and combined event cost on the nominal disturbed archive. Warm each method for 200 events, create a fresh filter, and exclude I/O, replay event creation, posterior storage and scoring from timed calls. Record median, p95, p99, max and strict exceedance counts at 1 ms and 10 ms. The 10 ms gyro period is the filter-event deadline used for this open-loop timing exercise. Parallel evaluation is used only for numerical accuracy. The software, hardware, reproduction commands and measured results are in the [project report](../reports/project_report.md).
