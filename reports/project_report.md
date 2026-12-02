# Project report — 2 December 2026

The [new project introduction](project_introduction.pdf) extends the two-angle results below with the nine-condition stress comparison at 2, 8, and 32 angles. The [complete stress table](../results/torus-stress/report.md) includes all four estimators and paired intervals.

## Outcome

The project now has a reproducible circular-noise simulator and a paired two-angle local-filter benchmark. The requested four-way comparison is implemented, mathematically documented, and evaluated on 1,000 independent trial streams per noise condition. Every method sees the same prior and observations within each trial. The project is still an estimation testbed; rigid-body estimation and control are future releases.

The package, configuration, tests, derivations, and generated outputs remain local to `geometric-estimation-control`. Nothing was published externally. No new heavy dependencies were introduced for this milestone.

## Mathematical work completed

The [filtering derivations](../docs/filtering_derivations.md) specify the uniform local prior, derive the covariance of the cosine-copula von Mises pair, and prove the gain's minimum-variance property within the linear surrogate. They derive the Joseph covariance update and explain why the additive torus needs an identity local reset Jacobian away from the cut. They also show the equivalence between wrapped additive correction and coordinatewise circle multiplication.

The covariance input is computed from the declared law, not fitted to evaluation data. Full and diagonal variants use the same marginal moments; only off-diagonal noise information is omitted by the diagonal ablation. In this configuration process covariance is already diagonal, so the ablation changes measurement covariance only. The computed matrices, in rad^2, are:

    Q = diag(0.06460084977778945, 0.06460084977778945)
    R(lambda=0) = diag(0.29822837767374477, 0.13417417863445225)
    R(lambda=0.8) = [[0.29822837767374477, 0.03279236554927979],
                     [0.03279236554927979, 0.13417417863445225]]

Quadrature orders 128 and 256 differed by at most 1.56e-15 rad^2 for these covariances. This is numerical refinement evidence, not a certified rounding bound. The underlying rejection/inversion proofs and error qualifications are in [noise_models.md](../docs/noise_models.md).

The local linear model is not an exact global torus posterior: finite-concentration noise can cross the local chart cut. Ordinary innovations are deliberately a coordinate ablation. These experiments do not imply that every EKF suffers the same failure or that a manifold UKF/invariant EKF would perform better.

## Evaluation results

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

## Verification and reproducibility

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

## Remaining work and next milestone

The requested two-angle comparison is complete. The broader torus benchmark still needs predeclared stress conditions and dimensions 8/32 using explicitly independent dependent-pair blocks. A useful next gate is to test whether the small covariance effect persists under those changes without changing information or tuning budgets.

SO(3) primitives and their zero/pi branch tests remain unfinished. They precede rigid-body truth integration, sensors, observability analysis, strong geometric filters, and any justified invariant-filter workstream. Nominal constrained MPC and an explicit stochastic MPC formulation remain separate later releases.

Serial prediction/update/combined latency has not been measured. Batched evaluation throughput is not used to claim the <1 ms target. The environment remains a project venv sharing existing numerical packages; clean cross-platform installation, dependency warning cleanup, licensing, and a dedicated version-controlled release remain engineering gates. Numerical quadrature/inversion rounding is audited rather than formally certified. No publication or deployment is part of this milestone.
