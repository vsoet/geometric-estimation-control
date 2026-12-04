# Attitude sensors, outages and replay

The simulator now records what an estimator would receive during a 30-second run. Each log contains a 100 Hz gyroscope, a 5 Hz orientation sensor subject to outages, and the applied 20 Hz torque. There are six logs across two motions. Each motion has uninterrupted, early-outage and late-outage versions. [Sensor model and distinguishability proof](../docs/attitude_sensors.md) · [Pilot configuration](../configs/attitude_sensors.json)

![First sixteen seconds of the slew and hold. The gyro continues throughout. Shaded intervals show missing orientation observations in otherwise identical records.](../results/sensors-slew-hold/sensor_replay.png)

The gray curve is a body-axis gyro reading including bias and measurement noise. The orange points are rotation angles relative to the initial true attitude, calculated from the noisy orientation matrices for display. The files contain the full vectors and matrices. The blue curves use scoring truth.

## What is in each log

| Scenario | Gyro readings | Orientation readings | Last orientation before the gap | First orientation after the gap |
|---|---:|---:|---:|---:|
| Nominal | 3,001 | 151 | — | — |
| Early outage [2, 4) s | 3,001 | 141 | 1.8 s | 4.0 s |
| Late outage [12, 14) s | 3,001 | 141 | 11.8 s | 14.0 s |

There are 600 applied commands and no new command at 30 s. Outages remove exactly ten scheduled orientation samples. The 2.2 s spacing between observations includes the 0.2 s preceding the first missed sample. Shared observations have identical values across scenarios. Each gyro tick uses the current body rate, current random-walk bias and a fresh noise draw. The orientation sensor right-multiplies the true body-to-inertial rotation by a sampled rotation. [Clocks, noise scales and bias indexing](../docs/attitude_sensors.md)

**Motion 1** reuses the exact torque-driven, externally disturbed archive verified in milestone 1. Early and late refer to time on that motion. **Motion 2** executes a six-second 30° open-loop slew about the first principal axis from rest, followed by 24 seconds of stationary hold, with zero external torque disturbance. It inherits the first pilot's inertia, torque limits, initial attitude and clocks. Sensor draws and bias drift use the same streams between motions, and each motion generates readings from its own truth. [Original-motion metrics](../results/sensors-saved/metrics.json) · [Slew/hold metrics](../results/sensors-slew-hold/metrics.json)

### Why the second motion reaches rest at 30°

Let Δ be the 0.05 s command period and H=60 the number of commands in a half-slew. On the first half, sample a unit plateau with raised-cosine ramps at the interval midpoints. At distance t from the nearest half-slew edge the shape is q=(1−cos(π min(t/0.25,1)))/2. On the second half use the negative of that sequence. Let the angular accelerations be a times those signed samples. The integrated change in rate is zero because their sum is zero. Starting from rest, integrating each held acceleration for Δ gives total angle Δ² times the sum of (2H−k−1/2) times the k-th acceleration, indexed from zero. Pairing k and k+H leaves aΔ²H times the sum of the positive shape samples. Dividing the target angle by that coefficient (with a removed) fixes the amplitude. An x-axis torque of Jₓₓ times the prescribed acceleration produces this motion by the principal-axis equation. The physical applied acceleration is piecewise constant on actuator holds.

The peak applied torque was **0.114240 N m**, below the **0.120 N m** x-axis limit. Across all 12,001 truth ticks, the maximum principal-angle difference from the piecewise quadratic analytic solution was 7.07 × 10⁻¹⁵ rad, and the maximum body-rate difference was 2.31 × 10⁻¹⁵ rad/s or less. The maximum computed hold rate was below 1.72 × 10⁻¹⁷ rad/s. This verifies a nominal open-loop reference for sensor testing. Feedback tracking and disturbance rejection are later controller experiments.

## What the data distinguish

A gyro reading gives rate plus bias. One exact orientation reading adds attitude, leaving three undetermined directions between rate and bias. Two exact orientations on a constant spin shorter than a half-turn recover the spin from their relative rotation. On a general changing-axis trajectory the rate dynamics matter. Our derivation gives a sufficient bound B<1 for local recovery of **all nine starting coordinates** from two bracketing orientations and the first gyro reading, conditional on known inertia and the full applied and external torque history. [Proof and hypotheses](../docs/attitude_sensors.md)

| Motion | Largest B, nominal | Largest B, early outage | Largest B, late outage |
|---|---:|---:|---:|
| Original disturbed trajectory | 0.06586 | 0.68094 | 0.40266 |
| Principal-axis slew and hold | 0.03030 | 0.35278 | 0.03030 |

Entries round upward. All 150 nominal and all 140 retained adjacent pairs in each outage scenario met the condition on each motion. The late slew/hold column is the maximum over the entire run. For its 11.8–14.0 s hold window alone, B was below 0.00190. Centered rate perturbations on the first longest window of each scenario checked the endpoint derivative independently. Halving the perturbation from 10⁻⁵ to 5 × 10⁻⁶ rad/s changed the normalized derivative by less than 3 × 10⁻¹⁰ in operator norm in all six checks. These are paired numerical checks on two trajectories.

An estimator only gets the applied torque. The mathematical notes construct two physically admissible rate and bias paths with identical noiseless gyro and orientation logs when hidden torque and bias increments can differ. In that example a body rotates slightly inside the orientation intervals and returns to the same attitude at every scheduled reading. A changing bias cancels the gyro signal. Thus conditional recovery under fixed inputs cannot establish actual bias accuracy under hidden forcing and noisy measurements. The filters will be scored against saved bias and attitude truth in later milestones.

## Replay and reproduce

Each version-1 estimator archive contains clock scalars `tick_hz` and `end_tick`, integer `gyro_tick`, `orientation_tick` and `input_tick` arrays, and corresponding `gyro_rad_s` (N×3), `orientation_b_to_i` (M×3×3), and `applied_body_nm` (K×3) arrays. A missing orientation has no record. Loading the archive validates its schema, clocks, shapes, finiteness and rotation-group defects. Iterating yields one event per distinct arrival time plus the terminal state. For example, the following uses just one file.

```python
from geometric_estimation.models.attitude_sensors import SensorReplay

log = SensorReplay.load("results/sensors-slew-hold/measurements-early.npz")
events = list(log.events())
first_after_gap = next(e for e in events if e.tick >= 1600 and e.orientation_b_to_i is not None)
assert first_after_gap.time_s == 4.0
```

For filtering, propagate to the event using the previous applied torque, assimilate the available readings, then retain any `next_applied_body_nm` for the following interval. Supply the same public model, initialization information and per-tick noise parameters to each estimator. Scoring uses `scoring-bias.npz` (one bias per gyro tick) and the appropriate truth archive. The bundle for the slew includes `scoring-truth.npz`. Seed, noise realizations, future data and scoring arrays are outside the estimator input.

From the project directory with the prepared environment, choose fresh output directories. The first command is needed when the original truth bundle is absent.

```powershell
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_truth --config configs/attitude_truth.json --output results/my-truth
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_sensors --truth-dir results/my-truth --config configs/attitude_sensors.json --motion saved --output results/my-saved-sensors
.\.venv\Scripts\python.exe -m geometric_estimation.experiments.attitude_sensors --truth-dir results/my-truth --config configs/attitude_sensors.json --motion slew-hold --output results/my-slew-sensors
.\.venv\Scripts\python.exe reports/render_attitude_sensors.py results/my-slew-sensors
.\.venv\Scripts\python.exe -m pytest -q --basetemp=.tmp/pytest-sensors-all
```

The two full runs were each repeated in a separate process. All six measurement archives matched byte for byte, as did both bias archives, the generated slew truth, per-window bounds, numerical metrics and saved configurations on this machine. The 124-test suite passed, including 16 new cases. Tests cover noncoincident and simultaneous sensor ticks, half-open outage boundaries, noise-free readings, right-sided rotation noise, bias indexing, stream isolation, actuator handoff, the conditional derivative bound and the hidden-input counterexample. Existing plotting dependencies emitted deprecation warnings. [Tests](../tests/test_attitude_sensors.py)

The next milestone implements the coordinate EKF and multiplicative/error-state EKF on the same logs, derives their Jacobians and covariance resets, and checks noise-free and small-error behavior.
