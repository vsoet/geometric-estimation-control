# Geometric State Estimation and Stochastic Control

How much does respecting angular geometry improve state estimation, and when do correlations between sensors change the answer? This research project uses paired simulations to compare wrapped and ordinary measurement residuals and full and diagonal noise covariance. It is building toward rigid-body attitude estimation and stochastic control.

- [Working paper (PDF)](reports/project_introduction.pdf) and [LaTeX source](reports/project_introduction.tex)
- [Milestones and current progress](docs/status.md)
- [Benchmark results and figures](results/torus-stress/report.md)

The torus experiments are complete for the tested scenarios at 2, 8, and 32 angles. The SO(3) exponential and logarithm are implemented and verified. Rigid-body truth simulation is the next milestone.

![Effect of retaining noise cross-covariances across the three tested dimensions](results/torus-stress/covariance_effect.png)

Reproduce the [stress experiment](docs/torus_stress_protocol.md) from the installed checkout:

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_stress --config configs/torus_stress.json --output results/new-stress
.\.venv\Scripts\python.exe reports/render_torus_stress.py results/new-stress
```

The [two-angle project report](reports/project_report.md) gives the earlier baseline results and mathematical qualifications.

## Run the paired filter benchmark

From this project directory in PowerShell, choose a new output directory:

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --config configs/torus_benchmark.json --split evaluation --output results/my-benchmark
```

Use `--split smoke` for 8 trials or `--split pilot` for 64 trials; the evaluation uses 1,000 independent trial streams per condition. No parameters were tuned between the pilot and evaluation. Outputs: `benchmark.png`, `report.md`, `metrics.json`, `trials.csv`, `config.json`, and `raw.npz`. Rebuild the report/figure without resampling using:

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_benchmark --replot results/my-benchmark
```

The [published evaluation snapshot](results/torus-evaluation/report.md) records the original run. The [paired protocol](docs/paired_torus_protocol.md) specifies the prior, input parity, failure policy, and statistical procedure. Use a new output directory to regenerate raw data.

## Run in the prepared workspace

From this project directory in PowerShell:

```powershell
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_demo --config configs/torus_smoke.json --output results/my-run
```

The output directory must not already exist. Results include `diagnostic.png`, `metrics.json`, `config.json`, and compressed `raw.npz`. The installed entry point `geometric-demo` accepts the same arguments. A failed diagnostic exits nonzero, retaining its outputs for inspection. Plot regeneration uses the persisted arrays and metrics:

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.torus_demo --replot results/my-run
```

The [initial diagnostic figure](results/verified/diagnostic.png) is included. Raw output and machine-specific logs are kept out of source control. Regenerate them from the tracked configuration. The PNG can be regenerated without resampling. NPZ arrays load with `numpy.load(..., allow_pickle=False)`.

## Installation on another machine

Tested runtime: CPython 3.13.5, Windows x86_64. `pyproject.toml` permits Python >=3.11, but other versions/platforms are not yet verified. `requirements-lock.txt` pins the observed dependency closure, including test/build tools; it is an exact-version specification, not a wheel-hash lock or cross-platform compatibility guarantee.

```powershell
# Substitute a working Python interpreter if `python` is not on PATH.
python -m venv .venv
New-Item -ItemType Directory -Path .tmp -Force | Out-Null
$env:TEMP = (Resolve-Path .tmp).Path
$env:TMP = $env:TEMP
.\.venv\Scripts\python.exe -m pip install -r requirements-lock.txt
.\.venv\Scripts\python.exe -m pip install --no-build-isolation --no-deps -e .
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest
```

Use the Python installation path on your machine if the WindowsApps alias fails. Project-local temporary paths avoid an observed Windows long-path error during editable-wheel creation. The clean installation procedure above has not yet been tested on a second environment. Run metadata records loaded dependency versions. The reference environment emitted Matplotlib/pyparsing deprecation warnings.

## Mathematical contract

- [Model and conventions](docs/mathematical_model.md): domains, branch choices, units, proofs, future rigid-body conventions.
- [Noise models](docs/noise_models.md): rejection proof, theoretical moments, inverse-CDF error bound, statistical thresholds, exact references read.
- [Decisions](docs/decisions.md): scope, dependency and configuration choices, unresolved issues.
- [Benchmark protocol](docs/benchmark_protocol.md): fair comparisons and latency requirements for subsequent work.
- [Filtering derivations](docs/filtering_derivations.md): exact noise moments, local updates, gain optimality for the surrogate, covariance reset, and limits.

The inverse CDF has a derived exact-arithmetic discretization bound and independent quadrature audits. Those are distinguished from certified floating point error bounds, which are not supplied. Monte Carlo tests support implementation correctness under the tested configurations; they do not prove statistical optimality, filter stability, or real-time performance.

Same-environment replay was checked for exact array and metric equality. Across environments, use the explicit deterministic test tolerances (at most 1e-12 for the stated recurrence/residual checks), the configured CDF tolerance, and the derived sampling thresholds; bitwise agreement, identical plot rendering, and cross-version random streams are not promised.

Current filters are local linear torus estimators. The SO(3) geometry primitives are ready for rigid-body simulation. Subsequent milestones cover rigid-body filters, conditional invariant filtering, nominal MPC, stochastic MPC and performance measurements. Licensing is deferred to release preparation.
