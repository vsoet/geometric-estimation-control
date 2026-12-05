# Project status

Updated 5 December 2026 (Europe/Berlin).

## Steps 14–16 complete — final disturbance-estimation decision

The optimized sensor-only EKF preserved the constant-load benefit but missed the filter latency and independent-load fallback gates. The original EKF and nominal MPC remain the release defaults. All 48 runs were audited and 165 tests passed. [Final report](../results/attitude-disturbance-final/report.md) · [Reproduction protocol](attitude_disturbance_final.md)

## Steps 9–10 complete — persistent-load sensitivity

The local audit verified all 92 scheduled runs. In eight held-out constant-load diagnostic pairs, feeding the true load to the EKF reduced mean hold RMSE from 8.666° to 0.788° and improved settling from 4/8 to 8/8. The tenfold gyro-bias random-walk adjustment worsened hold RMSE and failed the declared screen. The existing release defaults are retained. The follow-up continued with disturbance identifiability and a sensor-only EKF. [Results](../results/attitude-load-sensitivity/report.md) · [Working plan](attitude_roadmap.md#active-working-plan)

## Step 8 complete - persistent-load diagnosis

All 72 matched simulations completed. Exact-state feedback settled in every case; EKF feedback settled in only 1/12 with PD and 2/12 with nominal MPC. Disabling the deadline-only fallback changed no tracking results. This diagnosis informed the completed Steps 9–10 sensitivity study. [Diagnostic and frozen table](attitude_persistent_load_diagnosis.md)


## Stochastic MPC extension complete - verified paired comparison

The shared-input scenario formulation was derived and evaluated against nominal MPC on 24 matched pairs. All 48 simulations were replayed and audited from raw traces. Scenario MPC took longer to solve without a clear hold-tracking gain. Both controllers settled in only 2/12 constant-load trials; nominal remains the comparison baseline, not a robust or real-time guarantee. [Derivation and results](attitude_stochastic_mpc.md#verified-result-4-december-2026)


## Milestone 7 complete — reproducible attitude release

The isolated Windows wheel installation passed all 158 tests and reproduced the pointing demo, frozen 72-trial benchmark and closed-loop figure. The verifier checks each trial's non-timing results against the frozen archive and records observed deadline exceedances separately. [Reproduction commands](../README.md#reproduce-the-attitude-release) · [Typeset release note](../reports/attitude_release.pdf) · [Verification data](../results/attitude-release/)

## Milestone 6 complete: held-out estimated-state feedback

All 72 simulations across eight held-out seeds passed the settling and applied-limit checks. The EKF and UKF tracked practically identically. Both used PD fallback at about 9–10% of decisions, versus 0.1% for exact-state MPC. Bias mismatch increased estimated-state hold error. The full suite passed 158 tests. Milestone 7 is the reproducible release. [Project report](../reports/project_report.md) · [Closed-loop results](attitude_closed_loop.md) · [Run archive](../results/attitude-closed-loop-evaluation/)

## Archived handoff: closed-loop estimated-state pilot

The one-seed pilot compared exact-state, multiplicative EKF and UKF feedback across the same three scenarios. All nine runs passed the settling and actuator checks. The estimated-state runs logged solver fallbacks. [Pilot comparison](attitude_closed_loop.md#first-run-results)

## Archived handoff: exact-state pointing and nominal MPC

Milestone 5 is verified for the simulation-only pilot. The 24-step constrained MPC met the settling target in both cases; PD had lower perturbed hold RMSE (0.137 vs 0.993 degrees) and used less effort. A deliberately failed real solver call invoked PD and the run then resumed MPC, with no applied torque-limit violations. All 155 tests passed. See the [MPC comparison](attitude_mpc.md) and [PD baseline](attitude_pointing_baseline.md). Full pilot outputs are local in `results/attitude-mpc-comparison/`.

## Published milestone 4 — manifold UKF and paired evaluation

All three filters completed 1,000 held-out seeds in each of five conditions. The largest mean UKF–multiplicative EKF attitude RMSE difference was 0.0000125°. Tenfold bias drift reduced UKF nominal 95% joint ellipsoid coverage from 98.29% to 3.46%. The UKF derivation, raw trial metrics, warmed serial timing and working paper are public. [Report and reproduction commands](../reports/project_report.md) · [Filter derivation](attitude_ukf.md)

## Archived handoff: attitude EKF baselines

Attitude milestone 3 is complete locally. A coordinate EKF with modified Rodrigues parameters and a right-multiplicative error-state EKF ran on all six saved logs. All twelve runs completed 3,001 posterior events. Their paired attitude RMSE differences were 0.000083°–0.000190° (rounded), with the multiplicative EKF lower on each log. These are two trajectories with shared draws. [Project report and reproduction commands](../reports/project_report.md) · [Per-log metrics](../results/attitude-ekf/metrics.json)

The [derivations](attitude_ekf.md) cover the discrete state and sensor Jacobians, MRP shadow and multiplicative injection resets, process approximation and shared prior. Centered differences agreed within 1.34 × 10⁻¹⁰ entrywise for all Jacobians and within 3.48 × 10⁻¹³ for dense covariance transport. The full suite passed 142 cases. Independent replays reproduced the deterministic outputs. Next is a manifold UKF and a frozen multi-trial estimator benchmark. Filter-only pilot latency is recorded in the report; closed-loop behavior awaits the controller milestones.

## Archived handoff — attitude sensors and replay

Milestone 2 of the [attitude roadmap](attitude_roadmap.md) is complete locally. Six estimator-facing logs cover the verified open-loop motion and a six-second 30° slew followed by a hold. Each motion has nominal, early-outage and late-outage versions. Each log includes 3,001 gyro readings and 600 applied commands. There are 151 nominal orientation readings and 141 with either two-second outage. Bias scoring truth is separate. [Report and reproduction commands](../reports/attitude_sensors.md) · [Slew/hold figure](../results/sensors-slew-hold/sensor_replay.png)

The torque-limited slew peaked at 0.114240 N m versus the 0.120 N m limit. Separate processes reproduced all six observation logs byte for byte. The full suite passed 124 cases, including 16 new ones. Under fixed known total torque and noiseless measurements, the derived local distinguishability condition held on every adjacent orientation pair on both motions. The proof includes a counterexample when hidden torque and bias paths can vary. [Derivation](attitude_sensors.md) · [Original motion metrics](../results/sensors-saved/metrics.json) · [Slew/hold metrics](../results/sensors-slew-hold/metrics.json)

Next is milestone 3. Implement a named-chart coordinate EKF and a multiplicative/error-state EKF, derive the prediction, observation and reset Jacobians, and compare both on identical saved logs. Estimator accuracy, stochastic bias recovery and latency are open measurements.

## Archived handoff — rigid-body truth simulator

Milestone 1 of the [attitude roadmap](attitude_roadmap.md) is complete locally. The simulator integrates body angular rate and body-to-inertial rotation under sampled actuator limits and separate external disturbances. The [pilot report](../reports/attitude_truth.md) gives the derivations, tolerance definitions, results, archive schema and reproduction commands. The [working paper](../reports/project_introduction.pdf) introduces the dynamics and numerical evidence in sections 6–7.

The 30-second seed-41307 pilot saved 12,001 states and 600 input intervals. Halving its 2.5 ms step changed the principal attitude angle by at most 6.50 × 10⁻⁸ rad and the rate by at most 1.59 × 10⁻⁹ rad/s, below the respective 10⁻⁵ rad and 10⁻⁶ rad/s budgets. A separate inertial-momentum solver confirmed agreement on the 100 Hz grid. The full suite passed 108 cases, including 22 new ones. A second full run reproduced the trajectory archive, config, metrics and figure byte for byte on the same machine. [Metrics](../results/attitude-pilot/metrics.json) · [Derivations](mathematical_model.md)

Run `python -m geometric_estimation.experiments.attitude_truth --config configs/attitude_truth.json --output results/my-attitude-pilot` from the installed checkout. Run `python -m pytest -q` for verification. The saved truth path in the working checkout is `results/attitude-pilot/truth.npz`.

Next is milestone 2, sensors and replay. Implement separate gyro, orientation and bias-drift streams, deterministic outage schedules and timestamp tests. Establish what is distinguishable from the selected measurements and motion. New forcing histories and closed-loop trajectories need their own numerical budget checks. The final benchmark, filter latency and nominal or stochastic control results remain open.

## Archived handoff — SO(3) geometry

The float64 hat, vee, exponential and shortest-vector logarithm are implemented in geometry/so3.py. The [working paper](../reports/project_introduction.pdf) derives the behavior at zero and the sign ambiguity at a half-turn, with the numerical thresholds in section 5. Its [LaTeX source](../reports/project_introduction.tex) is self-contained.

The complete suite passed 86 cases, including 30 new SO(3) cases. Independent references comprise analytic rotations, a general matrix exponential (scaled for the multiple-turn case), and quaternion rotations. Tests cover right multiplication, subnormal inputs, tied axes, both sides of the half-turn and invalid matrices. Reproduce with the project interpreter and `-m pytest tests/test_so3.py -q`. The GitHub snapshot records the current project state. The entries below preserve the earlier milestones.

The next milestone is the rigid-body truth integrator. Its first independent check is constant body rate against R(t) = R(0) exp(t hat(omega)). Geometry tests establish no integrator accuracy, observability or filter performance result.

## Archived handoff — torus stress and dimension evaluation

Nine predeclared scenarios are complete in dimensions 2, 8 and 32, with 1,000 matched trial IDs and four methods per cell. The larger states contain independent two-angle blocks. At 32 angles, full covariance reduced wrapped-filter mean trial RMSE by 0.191% in the reference condition, 0.0004% with aligned process and observation covariance, and 0.798% with opposed covariance. No observed reduction exceeded the predeclared 1% threshold. Broad measurement noise triggered the sustained angular-error event in all 1,000 32-angle trials for all methods. Numerical failure count was zero. Empirical intervals and familywise bounds are in the saved metrics.

[Project introduction](../reports/project_introduction.tex) · [PDF](../reports/project_introduction.pdf) · [All cells and figure](../results/torus-stress/report.md) · [Reproduction commands](../README.md). The 56-test suite passed, including dense-filter equivalence and dimension-specific failure handling. Independent execution reproduced the full metrics, trial arrays and sample trajectories byte for byte. Hashes are in reports/stress-replay.json. Remaining roadmap work begins with branch-tested SO(3) operations, then rigid-body simulation. Serial latency remains unmeasured.

## Archived handoff — paired two-angle filters

**Project:** Geometric State Estimation and Stochastic Control

**Current milestone:** Paired two-angle filter benchmark complete for the declared scenario. Four estimators cross ordinary/wrapped innovations with full/diagonal noise-covariance assumptions. Broader milestone 2 remains partial: dimension experiments and additional stress conditions are pending; SO(3) primitives from milestone 1 also remain pending.

**Completed artifacts:** `noise/moments.py`, `filters/torus.py`, `experiments/torus_benchmark.py`, fixed configuration, proof-backed filtering derivations, paired protocol, 54 passing tests, 64-trial pilot, 1,000-trial-per-condition evaluation, and a complete identical rerun. Current report: `reports/project_report.md`. Evaluation artifacts: `results/torus-evaluation/{benchmark.png,report.md,metrics.json,trials.csv,raw.npz,config.json}`. Verification: `reports/paired-test-results.xml` and `reports/paired-reproducibility.json`.

**Verified results:** Mean trial coordinate RMSE [rad]: independent noise, wrapped full/diagonal 0.295585 and ordinary full/diagonal 0.898845; dependent noise (lambda=0.8), wrapped full 0.295180, wrapped diagonal 0.295696, ordinary full 0.900855, ordinary diagonal 0.900853. Zero numerical failures in 8,000 algorithm-condition-trial runs; those runs share 1,000 trial IDs and are not 8,000 independent physical trials. Full/diagonal estimates coincide exactly in the independent condition. Dependent-noise wrapped diagonal-minus-full difference is 0.00051523 rad; approximate paired 95% bootstrap interval [0.00034862,0.00064718]. Its conservative simultaneous Hoeffding interval includes zero, so this small benefit is empirical evidence, not a distribution-free established improvement. Large ordinary-minus-wrapped effects remain positive under the stated simultaneous bounds. See the report for event counts and limits.

**Reproduction:** From this project directory:

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest --junitxml=reports/paired-test-results.xml
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --config configs/torus_benchmark.json --split evaluation --output results/new-paired-run
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --replot results/new-paired-run
```

Use a new output directory. The full evaluation rerun reproduces all arrays, metrics, and trial CSV exactly; report/figure regeneration preserves hashes. Source and frozen protocol hashes were checked. Earlier slice hashes are historical snapshots and need not match newly added code.

**Remaining mathematical/engineering issues:** Local linear covariance propagation does not describe an exact global torus posterior. Bootstrap intervals are approximate; numerical CDF and quadrature rounding is audited rather than certified. Only the fixed two-angle scenario is evaluated; no generalized estimator-superiority, global calibration, invariant-filter stability, controller, or timing claim is made. Environment still shares existing numerical packages and emits 14 dependency deprecation warnings; clean cross-platform installation and license remain release gates. No publication or unrelated-file changes.

**Next milestone:** Add predeclared prior/noise/chart stress conditions and independent dependent-pair dimensions 8/32, preserving paired information and trial-level uncertainty. Complete SO(3) exp/log and branch tests before rigid-body simulation. Measure serial latency separately before claiming the sub-millisecond target. Then proceed to the brief's rigid-body estimation/control gates.

**Scope changes or decisions needed:** No new user decision required. The simple additive model still cannot establish benefits of higher-order nonlinear propagation. Geometric/invariant filtering and nominal/stochastic MPC remain distinct.

## Archived initial-slice handoff

The remainder records the earlier first-slice state before filters were added; it is retained as milestone history.

**Project:** Geometric State Estimation and Stochastic Control

**Current milestone:** Requested initial vertical slice complete: local setup, mathematical conventions, two-angle example, circular noise, torus simulation, diagnostic artifacts, and verification. The roadmap's full milestone 1 remains partial because SO(3) primitives are not yet implemented.

**Completed artifacts:** Installable reference package and CLI; pinned dependency closure; development configuration; proof-backed model and noise notes; filtering/benchmark gates and decision record; 38 tests; `results/verified/{diagnostic.png,metrics.json,config.json,raw.npz}`; `reports/test-results.xml`; `reports/reproducibility.json`.

**Verified results and reproduction commands:** All 38 tests pass. The 50,000-pair conditions give mean cos(2pi(U-V)) of 0.00191042 and 0.39875545, against proved targets 0 and 0.4. Maximum audited CDF inversion residual across the configured tables is 6.88923e-9, below requested 1e-6. A complete rerun reproduces all raw arrays bitwise and all metrics exactly in the current environment; replotting preserves artifact hashes. Commands are below.

**Remaining mathematical or engineering issues:** Inversion discretization is bounded in exact arithmetic, but special-function/floating point errors are audited numerically rather than certified. Concentration support is intentionally restricted to [0,32]. The environment reuses existing system/user packages; a separate clean installation and cross-platform reproduction have not been verified. Matplotlib/pyparsing emit 14 deprecation warnings in the test run. No filters, SO(3) primitives, observability result, control, final benchmark, or latency measurement yet. No Git commit exists, so source hashes provide provenance. License is explicitly deferred to release preparation.

**Next milestone:** Derive and implement fair paired torus innovation comparisons with common priors/observations/noise information and full-vs-diagonal covariance ablations. Complete branch-tested SO(3) primitives as the remaining geometry gate before rigid-body simulation. Preserve independent tuning/evaluation seeds and trial-level failure accounting.

**Scope changes or decisions needed:** None requiring user input now. The brief's roadmap is preserved. Routine choices, provisional parameter rationale, and implementation limits are in `decisions.md`. Nothing has been published externally; all work is in the dedicated subfolder.

## Reproduction

From the project directory in PowerShell, using the prepared environment:

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest --junitxml=reports/test-results.xml
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_demo --config configs/torus_smoke.json --output results/new-run
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_demo --replot results/new-run
```

Choose a new output directory; the command refuses to overwrite an existing run. The console entry point `.\.venv\Scripts\geometric-demo.exe` was also exercised successfully. Installation and interpreter workarounds are in `README.md`.

`results/initial` preserves the first successful implementation run. `results/verified` is the final implementation's run, and `results/replay` is its independent command rerun. Final metadata source hashes match the current Python source, pyproject, and dependency lock. The mathematical docs and this status are maintained separately; they are not included in those source hashes.

## Mathematical and numerical evidence

| Item | Evidence | Interpretation |
|---|---|---|
| Two-angle example, epsilon=0.1 | Arithmetic mean 0, circular representative -pi; disagreement pi | Exact analytic derivation in mathematical_model.md, supported numerically |
| Wrap geometry | Boundary/adjacent-float tests, periodicity, idempotence, complex embedding | Numerical checks at declared tolerances, not all-float proof |
| Torus dynamics | Closed-form zero-noise case and independent complex-product check | Confirms indexing and discrete recurrence |
| Copula | Positive/zero/negative lambda tests; normalization and uniform marginals; Fourier moments | Derived law plus numerical sampler evidence |
| Configured marginal inversion | Audits below; concentration sweep includes 0 through 32 | Discretization bound and separate numerical evidence |
| Sensor residual recovery | Maximum wrapped difference from injected noise <9e-16 rad in the smoke run | Numerical agreement with proved wrapping identity |
| Reproducibility | All 12 arrays equal; complete metrics equal; regenerated artifact hashes equal | Current-environment observation, not a cross-hardware guarantee |
| Test report | 38 passed, 0 failed, 0 skipped | `reports/test-results.xml`; wall time is not filter latency |

| Kappa | Grid points | Exact-arithmetic CDF bound | Maximum residual at 81 audited quantiles |
|---|---:|---:|---:|
| 4 | 32,769 | 6.06193e-7 | 6.88923e-9 |
| 8 | 65,537 | 7.79217e-7 | 3.19068e-9 |
| 16 | 262,145 | 2.60844e-7 | 4.44249e-10 |

For kappa=16, 33,001 tail grid intervals accumulate zero additional mass in float64. The quantile search handles repeated CDF values explicitly, and tests cover extreme quantiles. This is one reason the exact-arithmetic bound is not advertised as a certified floating point bound. The reported quadrature audit also is not a uniform floating point proof.

The development trajectory has 401 observations over 20 s. Raw representative residual RMS is about 1.662 rad (independent) and 1.634 rad (dependent), versus wrapped residual RMS about 0.463 and 0.471 rad. These use the same observations within each residual comparison and illustrate representation effects. They are not filter errors, confidence intervals, or evidence that either dependence condition is intrinsically easier to estimate.

## Next concrete work and acceptance gate

1. Define the torus prior and local-error update, derive required covariance statistics from the joint density, and specify full/diagonal noise information fairly.
2. Implement ordinary-innovation diagnostic and wrapped/local manifold baselines; replay identical truth and observations per trial. Add failure logging before comparison plots.
3. Run a small paired pilot with disjoint tuning/evaluation seeds and trial-level summaries. Do not infer higher-order propagation advantages from the present additive model.
4. Complete SO(3) exp/log and branch tests before starting rigid-body integration; read precise filtering references before importing their algorithms.

No filter superiority, stochastic-control guarantee, or sub-millisecond performance result is claimed at this gate.
