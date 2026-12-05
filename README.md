# Geometric State Estimation and Stochastic Control

How much does respecting angular geometry improve state estimation, and when do correlations between sensors change the answer? This research project uses paired simulations to compare wrapped and ordinary measurement residuals and full and diagonal noise covariance. It is building toward rigid-body attitude estimation and stochastic control.

- [Working paper (PDF)](reports/project_introduction.pdf) and [LaTeX source](reports/project_introduction.tex)
- [Stochastic MPC comparison and reproduction commands](docs/attitude_stochastic_mpc.md#verified-result-4-december-2026) · [Verified results](results/attitude-stochastic-mpc-verification/)
- [Milestones and current progress](docs/status.md)
- [Reproducible release (PDF)](reports/attitude_release.pdf) · [LaTeX source](reports/attitude_release.tex) · [Verification data](results/attitude-release/)
- [Closed-loop pointing results and reproduction commands](reports/project_report.md#milestone-6--closed-loop-pointing-with-estimated-state)
- [Manifold UKF and EKFs on 1,000 paired trials per condition](reports/project_report.md) and [filter derivation](docs/attitude_ukf.md)
- [Benchmark results and figures](results/torus-stress/report.md)
- [Attitude EKF comparison on all six saved logs](reports/project_report.md) and [Jacobian and reset derivations](docs/attitude_ekf.md)

The torus experiments cover the tested scenarios at 2, 8, and 32 angles. The attitude testbed now uses verified SO(3) operations to simulate a torque-driven rigid body. Its first 30-second trajectory and step-refinement study are complete. [Attitude pilot report](reports/attitude_truth.md) · [Attitude roadmap](docs/attitude_roadmap.md)

## Reproduce the attitude release

Run these commands from the checkout root in PowerShell 7. The verified environment used Windows 11 x64 and CPython 3.13.5. Use new output paths. The pointing demo runs three feedback methods in three scenarios on one seed. The frozen benchmark uses eight held-out seeds and produces 72 runs. The maneuver is a $30^\circ$ slew over $6\,\mathrm{s}$ followed by a $24\,\mathrm{s}$ hold.

**Clean-environment verification**

The script builds and installs the wheel in a fresh virtual environment, checks the package and runs the tests, demo, frozen benchmark and verification. Supply a working Python executable with the optional **Python** parameter if needed.

~~~powershell
pwsh -NoProfile -File ./reports/check_release.ps1 -Output results/my-release-check
~~~

**Individual commands from an installed checkout**

~~~powershell
python -m pip install -r requirements-lock.txt -r requirements-mpc.txt
python -m pip install --no-build-isolation --no-deps .
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$env:MKL_NUM_THREADS='1'

# Pointing demo
python -m geometric_estimation.experiments.attitude_closed_loop --output results/my-pointing-demo

# Frozen benchmark and figure verification
python -m geometric_estimation.experiments.attitude_closed_loop_evaluation --output results/my-attitude-release/evaluation
python reports/verify_release.py results/my-attitude-release results/attitude-closed-loop-evaluation

# Regenerate the figure directly from the archived trials
python reports/verify_release.py results/my-release-figure results/attitude-closed-loop-evaluation --plot-only
~~~

The verifier checks the frozen configuration and all non-timing trial fields before regenerating the figure. Its JSON records timing separately, since solver latency varies with machine load. [Closed-loop protocol](docs/attitude_closed_loop.md) · [Frozen benchmark inputs](configs/attitude_closed_loop_evaluation.json) · [Reference trials](results/attitude-closed-loop-evaluation/trials.jsonl)

![Mean pointing error and fallback rates for the three feedback methods across the frozen benchmark](results/attitude-release/closed-loop-figure.png)

To rebuild the typeset note, run `pdflatex attitude_release.tex` twice from the `reports` directory.

## Run the rigid-body truth pilot

From the installed checkout, choose a fresh output directory.

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_truth --config configs/attitude_truth.json --output results/my-attitude-pilot
.\.venv\Scripts\python.exe -m pytest tests/test_rigid_body.py tests/test_attitude_truth.py -q --basetemp=.tmp/pytest-attitude
```

The runner saves every attitude and body rate, the requested and applied torques, and the hidden disturbances. It compares four time steps with an adaptive inertial-momentum reference. At the selected 2.5 ms step, halving the step changed attitude by at most 6.50 × 10⁻⁸ rad on this pilot. [Diagnostic figure](results/attitude-pilot/diagnostic.png) · [Numerical metrics](results/attitude-pilot/metrics.json)

## Replay the attitude sensors

Six ready-to-use logs pair a 100 Hz gyro and a 5 Hz orientation sensor on two motions. One motion performs a 30° slew over six seconds and then holds. Separate logs remove the orientation readings during the slew or during the hold. The gyro continues through both outages. [Sensor report and reproduction commands](reports/attitude_sensors.md) · [Distinguishability proof](docs/attitude_sensors.md) · [Slew-outage log](results/sensors-slew-hold/measurements-early.npz)

```python
from geometric_estimation.models.attitude_sensors import SensorReplay

log = SensorReplay.load("results/sensors-slew-hold/measurements-early.npz")
print(sum(e.orientation_b_to_i is not None for e in log.events()))  # 141
```

## Torus stress experiments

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

Use the Python installation path on your machine if the WindowsApps alias fails. Project-local temporary paths avoid an observed Windows path-length error during editable-wheel creation. The release check verifies the wheel in an isolated virtual environment on the same Windows machine. [Installed package versions](results/attitude-release/installed-versions.txt)

## Mathematical contract

- [Model and conventions](docs/mathematical_model.md) covers domains, branch choices, frame and torque conventions, the truth-step derivation and bounds on changes in error scores.
- [Noise models](docs/noise_models.md): rejection proof, theoretical moments, inverse-CDF error bound, statistical thresholds, exact references read.
- [Decisions](docs/decisions.md): scope, dependency and configuration choices, unresolved issues.
- [Benchmark protocol](docs/benchmark_protocol.md): fair comparisons and latency requirements for subsequent work.
- [Filtering derivations](docs/filtering_derivations.md): exact noise moments, local updates, gain optimality for the surrogate, covariance reset, and limits.

The inverse CDF has a derived exact-arithmetic discretization bound and independent quadrature audits. Those are distinguished from certified floating point error bounds, which are not supplied. Monte Carlo tests support implementation correctness under the tested configurations; they do not prove statistical optimality, filter stability, or real-time performance.

Same-environment replay was checked for exact array and metric equality. Across environments, use the explicit deterministic test tolerances (at most 1e-12 for the stated recurrence/residual checks), the configured CDF tolerance, and the derived sampling thresholds; bitwise agreement, identical plot rendering, and cross-version random streams are not promised.

The attitude release includes the coordinate EKF, the multiplicative error-state EKF, the manifold UKF, and the simulated pointing comparison with nominal MPC. Invariant filtering and stochastic MPC are separate research milestones.


## Final disturbance-estimation decision

The simulation follow-up is closed. The optimized disturbance estimator reduced constant-load hold RMSE from 9.31° to 0.703° and improved settling from 1/8 to 8/8. It exceeded the filter latency limit under independent loads and during the constant-load outage, and the fallback limit under independent loads. The released EKF and nominal MPC remain the defaults. [Verified closeout and failed gates](results/attitude-disturbance-final/report.md).
