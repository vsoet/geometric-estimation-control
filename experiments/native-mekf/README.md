# GSE native MEKF: offline prototype and benchmark

Optional C++17/Eigen module with pybind11 bindings. It mirrors the released Python multiplicative EKF: SO(3) Exp/Log and right Jacobian; estimator rigid-body midpoint prediction and its discrete Jacobian; process covariance; gyro, orientation-only and joint updates; Joseph covariance and local-chart reset. The normal prediction/update path uses fixed-size Eigen matrices. Both runs below completed with Eigen runtime allocation checks active in that path. This is an Eigen heap-allocation check, not proof about all allocation by Python, the bindings, or the runtime.

Python remains the reference implementation. This optional experiment does not change or replace the released estimator, simulator, controller, or UKF. This is an offline research benchmark, not flight readiness, hard real-time validation or a hardware result.

## Numerical parity

All six published synthetic measurement archives (two motions, each nominal/slew-outage/hold-outage) and the nominal slew/hold replay with a 60° initial attitude offset passed. There were 21,007 posterior events in each complete verification. The maximum native/Python differences were 1.20e-14 rad attitude, 1.01e-14 rad/s angular rate, 9.56e-15 rad/s bias, and 3.01e-17 in a covariance entry. The parity summary matched exactly on rerun. Separate checks covered non-diagonal inertia, prediction-only, gyro-only, orientation-only, joint updates, proper rotation, the half-turn log cut, input shape/dtype/strides, and positive-definite posterior covariances.

## Latency

Per-event, binding-inclusive prediction and update, no snapshots or I/O inside the timer. Five passes of 3,001 nominal replay events per implementation, alternating execution order and with the numerical libraries limited to one thread. Linux x86-64, Intel Xeon Platinum 8573C cloud CPU, GCC 14.2, CPython 3.12.16, NumPy 2.3.5, SciPy 1.17.0, Eigen 3.4.0, pybind11 2.13.6.

| Run | Implementation | Median (µs) | p95 (µs) | p99 (µs) | Max (µs) | Above 10 µs |
|---|---|---:|---:|---:|---:|---:|
| First | Python | 473.00 | 935.84 | 1471.85 | 10214.39 | 15,005 / 15,005 |
| First | C++ binding | 3.31 | 4.23 | 17.83 | 366.73 | 164 / 15,005 |
| Repeat | Python | 482.91 | 959.89 | 1444.92 | 11128.05 | 15,005 / 15,005 |
| Repeat | C++ binding | 3.32 | 4.21 | 9.00 | 2908.35 | 145 / 15,005 |

The native median and p95 are under 10 µs, but some calls exceeded 10 µs in both runs. This does not establish deterministic sub-10 µs latency. These comparisons use a same-host baseline, not the separately published 0.232 ms laptop result. Per-event-type breakdowns are in the [published benchmark JSON](../../docs/assets/native-mekf-results.json).

## Reproduce on Linux

Run from the repository root in a CPython 3.12 environment with a C++17 compiler and Eigen 3.4.0 headers. The reference source and synthetic replay fixtures are already in this checkout.

```bash
python -m pip install -r experiments/native-mekf/requirements.txt
# Set only if not installed under /usr/include/eigen3:
# export EIGEN_INCLUDE_DIR=/path/to/directory/containing/Eigen
bash experiments/native-mekf/build.sh
PYTHONPATH="$PWD/src" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  python -B experiments/native-mekf/benchmark.py --root "$PWD" --out experiments/native-mekf/my-benchmark.json
```

Use the directory containing the Eigen/ folder for EIGEN_INCLUDE_DIR. The build leaves Eigen assertions active with -UNDEBUG and enables EIGEN_RUNTIME_NO_MALLOC. The optional snapshot method is deliberately outside the timed path. Windows packaging and hardware dataset validation are not included.
