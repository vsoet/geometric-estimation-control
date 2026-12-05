# Project report — 4 December 2026

## Stochastic MPC extension — verified paired comparison

The six-scenario controller took longer to solve and showed no clear hold-tracking improvement over nominal MPC. A separate replay reproduced all 48 cases on the same 24 matched pairs. Both controllers settled in all 12 independent-load trials and only 2 of 12 constant-load trials in each archive. In the replay, constant-load decisions exceeded 50 ms **892 times with scenario MPC** and **225 times with nominal MPC**, out of 7,200 per controller. The paired estimates and their uncertainty are in the typeset report. [LaTeX working paper (PDF)](project_introduction.pdf) · [Protocol and reproduction commands](../docs/attitude_stochastic_mpc.md) · [Raw-trace audit](../results/attitude-stochastic-mpc-verification/audit.json)

## Milestone 7 — reproducible attitude release

An isolated Windows wheel installation passed all 158 tests and ran the pointing demo and frozen 72-trial benchmark. The release verifier checks the trial keys, frozen configuration, individual non-timing results and regenerated summaries. The figure shows mean hold error and solver fallback frequency from the archived trial records. [Typeset release note](attitude_release.pdf) · [Reproduction commands](../README.md#reproduce-the-attitude-release) · [Verification data](../results/attitude-release/)

## Milestone 6 — closed-loop pointing with estimated state

All **72 held-out simulations** met the settling criterion and respected the applied torque limits. The multiplicative EKF and manifold UKF produced nearly identical pointing errors. With either estimator, nominal MPC invoked the proportional–derivative (PD) fallback on **9.14–9.85%** of decisions per condition, compared with **0.10%** with exact-state feedback. [Closed-loop protocol and results](../docs/attitude_closed_loop.md) · [Run archive](../results/attitude-closed-loop-evaluation/)

### Held-out comparison

The plant performs a 30° slew over six seconds and then holds for 24 seconds. The same 24-step constrained controller receives exact simulated attitude and rate, a multiplicative EKF estimate, or a manifold UKF estimate. For each of eight held-out seeds, the three methods share the initial plant state and exogenous draws. Measurements are generated from each method's own trajectory, since feedback changes the applied torque and future state. The gyro runs at 100 Hz, orientation is observed at up to 5 Hz, and the controller runs at 20 Hz. [Controller formulation](../docs/attitude_mpc.md) · [Evaluation configuration](../configs/attitude_closed_loop_evaluation.json)

Hold RMSE uses the principal angle between the simulated plant and the reference at the 100 Hz scoring ticks from 6 to 30 seconds, inclusive. Each table entry averages eight per-run scores or sums the corresponding fallback decisions. Settling requires entering a 2° band within three seconds after the slew, followed by a one-second dwell on the scoring grid.

| Sensor scenario | Hold RMSE (°), exact / EKF / UKF | Fallback decisions out of 4,800, exact / EKF / UKF |
|---|---:|---:|
| Nominal | 0.5724 / 0.7432 / 0.7432 | 5 / 444 / 439 |
| Orientation outage, 2–4 s | 0.5724 / 0.8145 / 0.8145 | 5 / 447 / 447 |
| Tenfold true gyro-bias drift | 0.5724 / 1.0260 / 1.0255 | 5 / 473 / 443 |

The largest absolute paired mean UKF-minus-EKF difference in hold RMSE was **0.00044°** under tenfold bias drift. Its pointwise 95% interval was [−0.00151°, 0.00063°]. All three pointwise intervals lay inside the configured ±0.01° practical margin. In the bias-mismatch scenario, EKF feedback increased mean hold RMSE by **0.454°** relative to exact-state feedback (paired interval [0.181°, 0.726°]). Each interval uses the Student quantile and the standard error of eight within-seed differences. The scope is one simulated maneuver and eight held-out seeds. [Paired estimates and uncertainty](../results/attitude-closed-loop-evaluation/summary.json)

After orientation readings resumed, both estimators took **0.825 s** on average to recover to their estimator error band. The physical plant took **3.454 s** on average in those estimated-state runs to recover to the same angular band around the reference. Recovery is measured from sensor return to the start of a full 0.5 s dwell within 0.5° on the sampled grid. All recorded fallbacks were solver iteration-limit events. Three estimated-state decisions also exceeded 50 ms, and all three already invoked fallback. [Per-trial metrics](../results/attitude-closed-loop-evaluation/trials.jsonl) · [Example trajectories and solver logs](../results/attitude-closed-loop-evaluation/first-seed/)

### Verification and reproduction

All 158 tests passed. The archived summary and table regenerate exactly from the 72 trial records. The nine first-seed traces include the simulated plant, measurements, applied torque and per-decision solver status. The archived serial evaluation took about 7.5 minutes on the project laptop with CasADi 3.7.2. Solver timing and resulting fallback decisions can vary with machine load. [Saved run metadata](../results/attitude-closed-loop-evaluation/run.json)

From the repository root with the project installed, use a fresh output directory.

```powershell
python -m pip install -r requirements-mpc.txt
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
python -m geometric_estimation.experiments.attitude_closed_loop_evaluation --output results/my-closed-loop-evaluation
python -m pytest -q
```

## Milestone 4 — does unscented prediction improve attitude estimation?

On the verified 30° slew and hold, the manifold UKF and multiplicative EKF gave almost identical estimates. Their largest mean attitude RMSE difference was **0.0000125°**, during an orientation outage in the slew. The approximate paired 95% interval there was [0.0000101°, 0.0000148°], below the prespecified practical threshold of 0.01°. In contrast, starting the filters 60° from the true attitude gave the UKF a **0.1044°** mean advantage over the coordinate EKF (paired 95% interval for the reduction [0.0994°, 0.1094°]). The multiplicative EKF achieved essentially the same reduction. [Update derivations](../docs/attitude_ukf.md) · [Protocol frozen before evaluation](../docs/attitude_ukf_protocol.md)

### Held-out comparison

Each row uses 1,000 independent trial seeds conditional on a single disturbance-free motion. Within each seed all three filters receive the same saved observations, applied torques, prior and noise parameters. Across conditions the same seeds are reused. Each cell in the first three numeric columns is the mean of whole-trial attitude RMSEs over 3,001 posterior gyro ticks. The tail column averages within-trial angular p95s. The last column is the percentage of gyro ticks with the joint nine-state error inside the UKF's nominal 95% ellipsoid, averaged over trials. [All method and paired intervals](../results/attitude-ukf/evaluation/summary.json) · [Per-trial data and observation hashes](../results/attitude-ukf/evaluation/trials.jsonl)

| Condition | Coordinate EKF (°) | Multiplicative EKF (°) | UKF (°) | UKF tail (°) | UKF rate / bias RMSE (rad/s) | UKF coverage |
|---|---:|---:|---:|---:|---:|---:|
| Nominal | 0.31469 | 0.31480 | 0.31480 | 0.596 | 0.00416 / 0.00417 | 98.29% |
| 60° initial error | 0.42477 | 0.32035 | 0.32035 | 0.602 | 0.00423 / 0.00424 | 98.06% |
| Slew outage, 2–4 s | 0.39163 | 0.39179 | 0.39180 | 0.870 | 0.00443 / 0.00445 | 98.20% |
| Hold outage, 12–14 s | 0.32215 | 0.32226 | 0.32226 | 0.598 | 0.00416 / 0.00418 | 98.22% |
| Tenfold true bias drift | 0.56595 | 0.56604 | 0.56604 | 0.913 | 0.00522 / 0.00626 | 3.46% |

**Recovery.** The UKF took an average of 0.851 s after the slew outage and 0.060 s after the hold outage to start a continuous 0.50 s run of sampled errors within 0.5°. The UKF-minus-multiplicative recovery difference during the slew was +0.00141 s with a pointwise 95% interval of [−0.00134, 0.00416] s. During the hold their measured recovery times agreed on all 1,000 seeds. The protocol specified 0.10 s as a practically meaningful difference.

**Failures and calibration.** All 15,000 numerical filter runs completed. For each method and condition separately the zero-count one-sided 95% binomial upper failure bound is 0.299%, by solving the zero-event probability equation in the protocol. Severe bias mismatch reduced UKF coverage from 98.29% to 3.46% despite completion of every run. The state estimate and the reliability of its stated uncertainty are distinct experimental outcomes.

**Six archived logs.** On the disturbed three-axis motion the UKF's nominal, slew-period outage and later outage RMSEs were 0.35626°, 0.38425° and 0.37196°. On the reference slew and hold they were 0.36360°, 0.39318° and 0.37114°. These six cases share two trajectories and are separate from the 1,000-seed comparison. [Archived replay scores for all three filters](../results/attitude-ukf/saved.json)

### Verification, latency and reproduction

The UKF checks include Cholesky orientation and weights, full dense predicted covariance against a scalar sigma-point reference, gyro-only/orientation-only/joint regression against explicit sigma measurements and numerical resets, the small-error spin limit, frame equivariance and chart failures. Two independent complete benchmark executions produced byte-identical trial rows and summary JSON on the test machine. The runs took **58.3 and 60.2 minutes** using eight workers each. [Regression tests](../tests/test_attitude_ukf.py) · [Archived run metadata](../results/attitude-ukf/evaluation/run.json)

For a warmed serial replay on an AMD Ryzen 9 8945HS, Windows 11, CPU float64, CPython 3.13.5, NumPy 2.1.3 and SciPy 1.15.3, the combined median / p95 / p99 times were **0.270 / 0.364 / 0.438 ms** for the coordinate EKF, **0.232 / 0.300 / 0.376 ms** for the multiplicative EKF and **0.337 / 0.431 / 0.513 ms** for the UKF. No combined call exceeded 1 ms in these 3,001 events per filter. The timing archive splits prediction, gyro update and joint update and gives call counts, maxima and threshold exceedances. These are observed filter-only costs. [Timing data](../results/attitude-ukf/timing.json)

From an installed checkout, use fresh output directories. The public repository includes the compact scoring truth and bias files for the six archived logs. The held-out command regenerates the per-seed logs and records their hashes. Add `--keep-logs` to retain those archives.

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
python -m geometric_estimation.experiments.attitude_ukf saved --output results/my-ukf-saved
python -m geometric_estimation.experiments.attitude_ukf pilot --output results/my-ukf-pilot --workers 8
python -m geometric_estimation.experiments.attitude_ukf evaluation --output results/my-ukf-evaluation --workers 8
python -m geometric_estimation.experiments.attitude_ukf timing --output results/my-ukf-timing
python -m pytest -q
```

## Milestone 3 — two attitude EKFs on six saved logs

Both the additive coordinate EKF in modified Rodrigues parameters (MRPs) and the right-multiplicative error-state EKF completed all six 30-second logs. Both estimated attitude, body angular rate and gyro bias. In this paired pilot, changing the filter changed whole-log attitude RMSE by at most **0.000191°**. Removing orientation measurements during the early outage increased the multiplicative EKF's RMSE by **0.0278°** on the disturbed trajectory and **0.0295°** on the slew and hold, relative to the matching nominal runs. [Derivations](../docs/attitude_ekf.md) · [Machine-readable metrics](../results/attitude-ekf/metrics.json)

![Absolute attitude error for both EKFs and the paired difference on each log](../results/attitude-ekf/comparison.png)

### Paired results

Each entry is **coordinate / multiplicative**. RMSE uses the norm of the post-update physical error at all 3,001 gyro ticks, including the initial and terminal ticks. Attitude error is the principal relative angle. Rate and bias use body-coordinate vector differences. The early and late outages remove orientation samples on [2,4) s and [12,14) s, respectively.

| Motion | Orientation schedule | Attitude RMSE (°) | Rate RMSE (rad/s) | Bias RMSE (rad/s) |
|---|---|---:|---:|---:|
| Disturbed three-axis | Nominal | 0.356335 / 0.356214 | 0.003221 / 0.003217 | 0.003246 / 0.003242 |
| Disturbed three-axis | Early outage | 0.384129 / 0.383979 | 0.003199 / 0.003195 | 0.003246 / 0.003241 |
| Disturbed three-axis | Late outage | 0.371994 / 0.371911 | 0.003242 / 0.003238 | 0.003267 / 0.003264 |
| 30° slew and hold | Nominal | 0.363739 / 0.363596 | 0.003795 / 0.003790 | 0.003853 / 0.003848 |
| 30° slew and hold | Early outage | 0.393306 / 0.393116 | 0.003796 / 0.003790 | 0.003881 / 0.003875 |
| 30° slew and hold | Late outage | 0.371272 / 0.371130 | 0.003794 / 0.003789 | 0.003852 / 0.003847 |

The multiplicative filter had the lower observed attitude RMSE on all six logs. Those logs share one set of sensor draws and two motion histories, so the six differences supply descriptive evidence only. The three-axis runs each exercised one MRP shadow switch. The slew runs exercised none. Across the twelve runs the smallest posterior eigenvalue in right-body error coordinates was 2.635 × 10⁻⁸, and the largest entrywise covariance asymmetry was 2.033 × 10⁻²⁰. The fraction of ticks inside the nominal 95% nine-dimensional error ellipsoid ranged from 93.87% to 99.63%. Time correlation and the local Gaussian approximation limit the interpretation of this diagnostic. [Per-run scores, paired deltas and input hashes](../results/attitude-ekf/metrics.json)

### What was held equal

The common prior rotation vector was (0.18, −0.12, 0.24) rad, with zero mean rate and bias. Initial physical standard deviations were 0.10 rad for local angle, 0.12 rad/s for rate and 0.012 rad/s for bias on every axis. Both received identical applied commands and sensor events, processed simultaneous gyro and orientation readings together, used the same midpoint dynamics and assumed the same disturbance and sensor statistics. The coordinate EKF mapped the prior and process uncertainty into its current chart. Both used a fixed process approximation matching the rate-increment variance of a complete actuator hold. Bias increments were applied only at the gyro clock. No parameter was tuned per filter or log. Scoring truth, hidden torques and realized biases stayed outside the estimator interface. [Pilot settings](../configs/attitude_ekf.json) · [Model, chart policy and proofs](../docs/attitude_ekf.md)

### Derivative and covariance checks

The centered-difference audit used two perturbation sizes, all nine native coordinates, and four cases per method. It covered zero, a noncommuting motion, a near-half-turn and a crossing that forced the MRP shadow representation in both prediction and correction. The maximum absolute entrywise discrepancies over the audit were 1.079 × 10⁻¹⁰ for prediction, 1.334 × 10⁻¹⁰ for observation and 7.030 × 10⁻¹¹ for reset. The maximum discrepancy in a transported dense covariance against the finite-difference reset was 3.473 × 10⁻¹³. Separate end-to-end tests checked the actual simultaneous update with attitude/rate/bias correlations, matched physical priors, analytic noise-free rotation, asynchronous torque and sensor timing, small-error agreement and time-stamped failure at the relative half-turn. All 142 project tests passed, including 18 new cases. [Numerical audit](../results/attitude-ekf/jacobian_checks.json) · [Tests](../tests/test_attitude_ekf.py)

### Serial filter latency

The nominal disturbed log was replayed serially after a 200-event warm-up per method, using a fresh filter for timing. Hardware was an AMD Ryzen 9 8945HS on Windows 11, with CPython 3.13.5, NumPy 2.1.3, SciPy 1.15.3 and float64 CPU arrays. OpenBLAS, OpenMP and MKL thread limits were set to one. Times include method-local allocation, linear solves, covariance checks and reset. File loading, creation of replay events, posterior storage, truth scoring and plotting are outside the timed interval. Combined timing covers the prediction and available update for a tick, including the initial update-only tick. [Exact timings and call counts](../results/attitude-ekf/timing.json)

| Method | Timed operation | Calls | Median (ms) | p95 (ms) | p99 (ms) | Max (ms) |
|---|---|---:|---:|---:|---:|---:|
| Coordinate | Prediction | 3,000 | 0.216 | 0.354 | 0.459 | 1.211 |
| Coordinate | Gyro update | 2,850 | 0.082 | 0.143 | 0.188 | 0.666 |
| Coordinate | Joint update | 151 | 0.210 | 0.329 | 0.442 | 0.471 |
| Coordinate | Combined | 3,001 | 0.303 | 0.502 | 0.681 | 1.779 |
| Multiplicative | Prediction | 3,000 | 0.144 | 0.206 | 0.289 | 1.261 |
| Multiplicative | Gyro update | 2,850 | 0.095 | 0.140 | 0.200 | 0.754 |
| Multiplicative | Joint update | 151 | 0.172 | 0.220 | 0.341 | 0.444 |
| Multiplicative | Combined | 3,001 | 0.241 | 0.356 | 0.473 | 1.726 |

All measured sensor updates took under 1 ms. Two combined steps per method exceeded 1 ms. Neither method exceeded the 10 ms gyro interval in this run. Future closed-loop latency measurements must also include the controller and surrounding loop.

### Reproduce the comparison

From the prepared checkout, choose a fresh output directory. A second process reproduced all 12 posterior archives, the configuration, numerical scores, finite-difference audit and generated results table byte for byte. The plotting dependencies emitted deprecation warnings in the full test run.

```powershell
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_ekf --config configs/attitude_ekf.json --data-dir results --output results/my-ekf --timing
.\.venv\Scripts\python.exe reports/render_attitude_ekf.py results/my-ekf
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest-my-ekf
```

If the local scoring truth and bias archives are absent, first generate `attitude-pilot`, `sensors-saved` and `sensors-slew-hold` under a fresh data directory. Then pass that directory to `--data-dir`.

```powershell
$ekfData='results/rebuilt-ekf-inputs'
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_truth --config configs/attitude_truth.json --output "$ekfData/attitude-pilot"
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_sensors --config configs/attitude_sensors.json --truth-dir "$ekfData/attitude-pilot" --motion saved --output "$ekfData/sensors-saved"
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_sensors --config configs/attitude_sensors.json --truth-dir "$ekfData/attitude-pilot" --motion slew-hold --output "$ekfData/sensors-slew-hold"
```

Next is the manifold UKF and a paired, multi-trial estimator benchmark with predeclared conditions and trial-level uncertainty. Invariant filtering and the two control milestones remain separate research questions.

## Archived report — paired torus benchmark, 2 December 2026

The [new project introduction](project_introduction.pdf) extends the two-angle results below with the nine-condition stress comparison at 2, 8, and 32 angles. The [complete stress table](../results/torus-stress/report.md) includes all four estimators and paired intervals.

### Outcome

The project now has a reproducible circular-noise simulator and a paired two-angle local-filter benchmark. The requested four-way comparison is implemented, mathematically documented, and evaluated on 1,000 independent trial streams per noise condition. Every method sees the same prior and observations within each trial. The project is still an estimation testbed; rigid-body estimation and control are future releases.

The package, configuration, tests, derivations, and generated outputs remain local to `geometric-estimation-control`. Nothing was published externally. No new heavy dependencies were introduced for this milestone.

### Mathematical work completed

The [filtering derivations](../docs/filtering_derivations.md) specify the uniform local prior, derive the covariance of the cosine-copula von Mises pair, and prove the gain's minimum-variance property within the linear surrogate. They derive the Joseph covariance update and explain why the additive torus needs an identity local reset Jacobian away from the cut. They also show the equivalence between wrapped additive correction and coordinatewise circle multiplication.

The covariance input is computed from the declared law, not fitted to evaluation data. Full and diagonal variants use the same marginal moments; only off-diagonal noise information is omitted by the diagonal ablation. In this configuration process covariance is already diagonal, so the ablation changes measurement covariance only. The computed matrices, in rad^2, are:

    Q = diag(0.06460084977778945, 0.06460084977778945)
    R(lambda=0) = diag(0.29822837767374477, 0.13417417863445225)
    R(lambda=0.8) = [[0.29822837767374477, 0.03279236554927979],
                     [0.03279236554927979, 0.13417417863445225]]

Quadrature orders 128 and 256 differed by at most 1.56e-15 rad^2 for these covariances. This is numerical refinement evidence, not a certified rounding bound. The underlying rejection/inversion proofs and error qualifications are in [noise_models.md](../docs/noise_models.md).

The local linear model is not an exact global torus posterior: finite-concentration noise can cross the local chart cut. Ordinary innovations are deliberately a coordinate ablation. These experiments do not imply that every EKF suffers the same failure or that a manifold UKF/invariant EKF would perform better.

### Evaluation results

The [predeclared protocol](../docs/paired_torus_protocol.md) uses 200 transitions over 10 s, independent process noise, measurement dependence lambda=0 or 0.8, and four algorithms. Smoke, pilot, and evaluation use distinct seed domains. The 64-trial pilot was followed by an unchanged 1,000-trial evaluation; no result-based tuning occurred.

Primary metric: average across trials of each trial's RMS principal-coordinate error across all 201 posterior ticks and both coordinates. Numerical failures would receive a pi-radian penalty and remain in the primary statistic; none occurred. Diverged complete trials were retained.

| Measurement law | Wrapped/full | Wrapped/diagonal | Ordinary/full | Ordinary/diagonal |
|---|---:|---:|---:|---:|
| Independent, lambda=0 | 0.295585 | 0.295585 | 0.898845 | 0.898845 |
| Dependent, lambda=0.8 | 0.295180 | 0.295696 | 0.900855 | 0.900853 |

Values are mean trial RMSE in radians. These are empirical results for the specified scenario. Full and diagonal variants coincide exactly when both specified noise covariances are diagonal, as expected from the recursions; equality was also verified in saved estimates.

**Wrapping effect.** Under dependent noise, ordinary/full minus wrapped/full is 0.605674 rad. Its approximate paired 95% bootstrap interval is [0.596498,0.614971]; the conservative simultaneous 95% Hoeffding interval is [0.268240,0.943109]. The latter excludes zero under the declared iid-trial model. The proof, family of eight contrasts, and distinction from bootstrap inference are in the protocol. This is not a general stability or arbitrary-operating-condition guarantee.

**Covariance effect.** Under dependent noise, wrapped/diagonal minus wrapped/full is 0.00051523 rad, with approximate paired 95% bootstrap interval [0.00034862,0.00064718]. The simultaneous Hoeffding interval [-0.336919,0.337950] includes zero. The observed covariance benefit is small and supported by approximate paired inference; it is not resolved by the conservative finite-sample bound. Ordinary/full versus ordinary/diagonal has no resolved improvement in its approximate interval either.

**Failure events.** A predeclared divergence event means at least five consecutive posterior ticks with either coordinate error greater than pi/2. Counts among 1,000 completed trials per method/condition:

| Measurement law | Wrapped/full | Wrapped/diagonal | Ordinary/full | Ordinary/diagonal |
|---|---:|---:|---:|---:|
| Independent | 0 | 0 | 908 | 908 |
| Dependent | 0 | 0 | 909 | 911 |

These are counts for a defined event, distinct from numerical failure. There were zero numerical failures across all eight method-condition cells. Do not pool those 8,000 method runs as independent trials: algorithms and conditions share trial-level randomness. Zero observed wrapped divergence is not proof of zero divergence probability.

**Uncertainty diagnostics.** Wrapped mean NEES was about 2.00 and Gaussian-reference coverage about 0.946–0.949. Ordinary mean NEES was about 19.4–19.7 and coverage about 0.636–0.638. The two-dimensional Gaussian reference is derived in the protocol; its hypotheses are not asserted for these posterior errors. These values are diagnostic evidence, not proof of calibration.

![Paired benchmark](../results/torus-evaluation/benchmark.png)

The [generated report](../results/torus-evaluation/report.md) records the full comparison. Reproduce the run to obtain the metrics JSON, trial CSV, and raw NPZ with truth, noises, measurements, estimates, and failure ticks.

### Verification and reproducibility

**54 tests passed**, with no failed or skipped tests. The 14 visible warnings originate from the existing Matplotlib/pyparsing dependency combination. Checks include:

- Known uniform-noise covariance, signed dependence, numerical marginal moments, and independent Monte Carlo covariance validation.
- Joseph covariance against an independent information-form calculation and the completed-square optimality identity.
- Branch-cut counterexample, common-chart equivalence, local finite-difference Jacobians, and preservation under a change of angular origin applied to the same physical observations.
- Serial/batched agreement, correct tick-zero assimilation, prior/noise-stream separation, full/diagonal equality in the independent condition, explicit numerical-failure penalties, and paired bootstrap resampling.
- All earlier geometry, normalization, sampler, and simulation tests.

The full 1,000-trial evaluation was rerun. Raw arrays, complete metrics, and trial CSV were identical. Rendering solely from saved output reproduced the report and figure hashes. The source and frozen protocol hashes matched the recorded run when checked. [Replay verification](paired-reproducibility.json)

From the project directory in PowerShell:

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --config configs/torus_benchmark.json --split evaluation --output results/new-benchmark
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --replot results/new-benchmark
```

Choose a fresh output directory. Use `--split smoke` or `--split pilot` for smaller workloads. Installation and the working Windows interpreter path are documented in [README.md](../README.md).

### Remaining work and next milestone

The requested two-angle comparison is complete. The broader torus benchmark still needs predeclared stress conditions and dimensions 8/32 using explicitly independent dependent-pair blocks. A useful next gate is to test whether the small covariance effect persists under those changes without changing information or tuning budgets.

SO(3) primitives and their zero/pi branch tests remain unfinished. They precede rigid-body truth integration, sensors, observability analysis, strong geometric filters, and any justified invariant-filter workstream. Nominal constrained MPC and an explicit stochastic MPC formulation remain separate later releases.

Serial prediction/update/combined latency has not been measured. Batched evaluation throughput is not used to claim the <1 ms target. The environment remains a project venv sharing existing numerical packages; clean cross-platform installation, dependency warning cleanup, licensing, and a dedicated version-controlled release remain engineering gates. Numerical quadrature/inversion rounding is audited rather than formally certified. No publication or deployment is part of this milestone.


## Final disturbance-estimation decision

The simulation follow-up is closed. The optimized disturbance estimator reduced constant-load hold RMSE from 9.31° to 0.703° and improved settling from 1/8 to 8/8. It exceeded the filter latency limit under independent loads and during the constant-load outage, and the fallback limit under independent loads. The released EKF and nominal MPC remain the defaults. [Verified closeout and failed gates](../results/attitude-disturbance-final/report.md).
