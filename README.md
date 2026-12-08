# Geometric State Estimation and Stochastic Control

How should a controller point a rigid body when its gyroscope drifts and its orientation sensor goes offline? This project builds a simulation of that problem and compares ways to estimate the body's motion and decide what torque to apply. It starts with a simpler question about angles: a heading of 1° differs from 359° by 2° along the shorter arc. Ordinary subtraction gives a difference of −358°.

**Start here:** [Final results and release decision](results/attitude-disturbance-final/report.md) · [Working paper (PDF)](reports/project_introduction.pdf) · [Reproduce the experiments](docs/reproduction.md)

![Pointing error over 30 seconds for both estimators, with the sensor outage shaded](docs/figures/pointing-overview.png)

*Example from the first held-out seed under constant disturbance and a temporary orientation outage. The trace shows the tracking behavior of that run. The table below summarizes all eight matched trials in each condition.*

## Optional reproductions

- [Native C++17 MEKF prototype](experiments/native-mekf/): parity checks and binding-inclusive timing against the Python reference.
- [EuRoC attitude replay](experiments/euroc-attitude/): offline six-state MEKF/UKF tests and a checksum-verified downloader. Raw sensor logs are not included.

Both experiments are separate from the released estimator and controller. Their results are summarized on the [project site](https://vsoet.github.io/geometric-estimation-control/).

## What the experiments found

| Experiment | Finding |
|---|---|
| **Estimating angles** | Computing the shortest angular residual reduced error substantially in the wrapped-angle benchmark. Retaining cross-sensor covariances gave smaller gains in the tested regimes. [Torus results](results/torus-stress/report.md) |
| **Estimating 3D attitude** | The multiplicative extended Kalman filter (EKF) and manifold unscented Kalman filter (UKF) achieved nearly the same attitude accuracy across 1,000 paired trials per condition. [Estimator benchmark](reports/project_report.md#milestone-4--does-unscented-prediction-improve-attitude-estimation) |
| **Choosing a pointing controller** | Scenario model predictive control (MPC) evaluated six disturbance predictions. It was slower than nominal MPC and showed no clear improvement in hold error in the paired comparison. [Scenario MPC results](docs/attitude_stochastic_mpc.md#verified-result-4-december-2026) |

### Final disturbance-estimation test

The final experiment kept the same controller and compared two estimators. The released filter uses gyro and intermittent orientation readings to estimate attitude, angular rate, and gyro bias. The candidate also estimates external torque from those readings. Each condition ran eight matched pairs, for 48 simulations in total. Hold error is the mean across the eight trials of each trial's root-mean-square pointing error during the hold.

| Disturbance condition | Released filter | Candidate filter | Settled, released → candidate |
|---|---:|---:|---:|
| Independent loads at each control interval | 0.773° | 0.630° | 8/8 → 8/8 |
| Constant body load | 9.309° | 0.703° | 1/8 → 8/8 |
| Constant body load with orientation outage | 9.602° | 0.842° | 1/8 → 8/8 |

**Release decision.** The project retained the multiplicative EKF and nominal MPC as defaults. The candidate improved constant-load tracking, but exceeded the allowed increase in fallback use under independent loads and the filter latency limit in two conditions. These results cover the simulated maneuver and disturbance conditions. [Decision criteria and paired uncertainty](results/attitude-disturbance-final/report.md) · [Trial data](results/attitude-disturbance-final/trials.csv)

## Run a demo

From the repository root in PowerShell 7, using the tested Windows x64 / Python 3.13.5 environment:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-lock.txt
.\.venv\Scripts\python.exe -m pip install --no-build-isolation --no-deps .
.\.venv\Scripts\geometric-demo.exe --config configs/torus_smoke.json --output results/my-angle-demo
```

The angle demo writes a plot and numerical metrics to the new output folder. For the 3D pointing demo, the frozen benchmark, or the clean-install release check, use the [reproduction guide](docs/reproduction.md).

## Explore the project

| Start with | Where to look |
|---|---|
| Understand the models and rotation conventions | [Working paper (PDF)](reports/project_introduction.pdf) · [LaTeX source](reports/project_introduction.tex) · [Mathematical model](docs/mathematical_model.md) |
| Follow the simulated pointing loop | [Noisy sensors, feedback, and actuation](docs/attitude_closed_loop.md) · [Nominal controller](docs/attitude_mpc.md) |
| Inspect how the final result was checked | [Final protocol and audit](docs/attitude_disturbance_final.md) · [Frozen inputs and traces](results/attitude-disturbance-final/) |
| Find implementation and tests | [Python package](src/geometric_estimation/) · [Configurations](configs/) · [Tests](tests/) |

The [release note](reports/attitude_release.pdf) documents the clean-environment verification of the nominal pointing release. The [project status](docs/status.md) records the subsequent simulation experiments and final closeout.
