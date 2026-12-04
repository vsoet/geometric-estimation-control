# Rigid-body truth pilot

The simulator saved a 30-second torque-driven trajectory with 12,001 attitudes and body rates. Halving the 2.5 ms truth step changed the attitude by at most 6.50 × 10⁻⁸ rad and the rate by at most 1.59 × 10⁻⁹ rad/s at the saved timestamps. The pilot passes its numerical acceptance criteria. The trajectory will serve as the common physical input for sensor replay. [Model and derivations](../docs/mathematical_model.md) · [Machine-readable results](../results/attitude-pilot/metrics.json)

![From top to bottom, body rates over 30 seconds, requested and applied x-axis torque with the disturbance, and peak attitude discrepancy versus integration step](../results/attitude-pilot/diagnostic.png)

## What was simulated

This is one open-loop input history. The initial body-to-inertial rotation vector is (0.22, −0.17, 0.31) rad and the initial body rate is (0.08, −0.04, 0.06) rad/s. Principal moments (1.8, 2.3, 3.1) kg m² give three distinct axes. At 20 Hz, axis i requests Aᵢ sin(νᵢt+φᵢ) N m, using amplitudes (0.16, 0.12, 0.10) N m, angular frequencies (0.55, 0.83, 1.31) rad/s and phases (0.1, 0.7, −0.4) rad. Axis limits (0.12, 0.10, 0.08) N m exercise saturation on all three axes. Clipping occurred on 264, 227 and 236 of the 600 input intervals, respectively. These are pilot choices to exercise changing rotation axes and input switches. Flight hardware and controller tuning are outside this experiment. [Configuration](../configs/attitude_truth.json)

At each actuator tick, draw a three-component disturbance with independent uniform coordinates on [−bᵢ,bᵢ], using half-widths (0.003, 0.003, 0.002) N m. The model assumes independent draws across ticks. The runner uses NumPy PCG64 with seed 41307, samples once, and supplies the same input arrays to all four step sizes and the reference solver. This law fixes the disturbance update period at 50 ms, independent of the truth step. The saved applied torque is the clipped command. To integrate truth, add the separately logged external disturbance.

## Acceptance and observations

The pre-run configuration sets peak comparison budgets of 10⁻⁵ rad in principal attitude angle and 10⁻⁶ rad/s in the body-rate vector norm. The attitude tolerance is about 0.029% of the roadmap's provisional 2° pointing band. The rate tolerance is a pilot allowance on a motion initialized at roughly 0.1 rad/s. Each solver must also have maximum Frobenius orthogonality defect and absolute determinant defect below 10⁻¹². A failed budget or group check gives a nonzero command exit and retains the metrics.

The independent reference integrates the matrix entries and **inertial** angular momentum with DOP853. It uses the applied and external torque arrays and restarts at each switch. The production solver uses **body** rate and a right-multiplied rotation exponential. The table compares them on the same 3,001 timestamps, 10 ms apart including both endpoints. RMS is over time after taking the principal angle or Euclidean rate-vector norm. [Derivations and interpretation](../docs/mathematical_model.md) · [Reference solver options](https://docs.scipy.org/doc/scipy-1.15.3/reference/generated/scipy.integrate.solve_ivp.html)

| Truth step | RMS attitude (rad) | Peak attitude (rad) | RMS rate (rad/s) | Peak rate (rad/s) |
|---:|---:|---:|---:|---:|
| 10 ms | 8.2383 × 10⁻⁷ | 1.3863 × 10⁻⁶ | 2.0088 × 10⁻⁸ | 3.3812 × 10⁻⁸ |
| 5 ms | 2.0595 × 10⁻⁷ | 3.4658 × 10⁻⁷ | 5.0212 × 10⁻⁹ | 8.4515 × 10⁻⁹ |
| **2.5 ms** | **5.1487 × 10⁻⁸** | **8.6644 × 10⁻⁸** | **1.2552 × 10⁻⁹** | **2.1127 × 10⁻⁹** |
| 1.25 ms | 1.2872 × 10⁻⁸ | 2.1661 × 10⁻⁸ | 3.1379 × 10⁻¹⁰ | 5.2815 × 10⁻¹⁰ |

Peak discrepancies fell by about a factor of four at each halving in this experiment. The 2.5 ms run had maximum orthogonality defect 2.24 × 10⁻¹⁴ or less and determinant defect 1.29 × 10⁻¹⁴ or less over all 12,001 states. The largest orthogonality defect over any of the four runs was below 5.26 × 10⁻¹⁴.

Directly comparing the saved and half-step solutions on **all 12,001 saved ticks** gave RMS discrepancies of 3.8614 × 10⁻⁸ rad and 9.4144 × 10⁻¹⁰ rad/s. For example, rescoring the same sequence of attitude estimates against these two truth arrays can change its attitude RMSE by at most their RMS angle discrepancy in exact rotation arithmetic. The proof and the corresponding bound for empirical tails are in the model notes. The group defects above quantify the observed departure from proper rotation matrices in float64. Further truth refinements require a new audit for each materially different pilot, including closed-loop motion. [Score bounds](../docs/mathematical_model.md)

## Verification beyond step refinement

- **Analytic trajectories.** Positive, negative and zero principal-axis rates, with an oblique axis and a nonidentity starting attitude, match quaternion-based reference matrices to 7 × 10⁻¹⁴ absolute entrywise tolerance. Piecewise constant acceleration along one principal axis tests the sampled torque direction, clipping before the disturbance, and the terminal timestamp. A freely precessing symmetric top checks the gyroscopic sign against the analytic body-rate solution.
- **Conservation.** A separate six-second torque-free asymmetric-body case uses an off-diagonal inertia tensor, initial rate (0.7, −0.5, 0.9) rad/s and a 1 ms step. The maximum of ‖H(t)−H(0)‖₂ was 1.503 × 10⁻⁷ kg m²/s, below the test limit of 2 × 10⁻⁶ kg m²/s. Maximum absolute kinetic-energy drift was 4.0427 × 10⁻⁸ J or less, below 3 × 10⁻⁷ J. The test checks the vector in inertial coordinates at every tick. [Physical test cases](../tests/test_rigid_body.py)
- **Numerical reference and replay.** Tests check the adaptive reference against principal-axis forcing, angle scoring at 2 × 10⁻¹³ rad and π, failure under a deliberately tightened budget, identical saved arrays under replay, and the effect of changing the seed. An independent invocation of the full 30-second pilot reproduced every saved state, input, numerical metric and the diagnostic PNG byte for byte in the same Windows/Python environment. The trajectory archive's SHA-256 was `70af8a313646bf0d8e1f1cc056a4bdfe1a94e506aa66efcdb4160bc95a64b1c3`. The complete suite passed 108 tests, including 22 new tests. The plotting dependencies emitted deprecation warnings. [Experiment tests](../tests/test_attitude_truth.py)

## Reproduction and saved data

From the installed project checkout, choose a fresh output directory.

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_truth --config configs/attitude_truth.json --output results/my-attitude-pilot
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest-attitude
```

The command saves `config.json`, `metrics.json`, `provenance.json`, `diagnostic.png` and `truth.npz`. Provenance includes package versions, precision, machine information, Git revision and source hashes. Load the archive with `numpy.load(path, allow_pickle=False)`. At the pilot settings it contains the following arrays.

| Array | Shape | Meaning |
|---|---|---|
| `time_s` | (12001,) | State timestamps, 0 through 30 s inclusive |
| `rotation_b_to_i` | (12001, 3, 3) | Matrix mapping body coordinates into inertial coordinates |
| `rate_body_rad_s` | (12001, 3) | Angular velocity in body coordinates |
| `input_time_s` | (600,) | Left endpoints of held input intervals |
| `command_body_nm`, `applied_body_nm`, `disturbance_body_nm` | (600, 3) each | Requested, clipped and hidden body torques in N m |

The next milestone adds gyro bias drift, sampled gyroscope and orientation observations, outages and replay logs. It must establish which states those sensors distinguish under the chosen motion before interpreting estimator accuracy.
