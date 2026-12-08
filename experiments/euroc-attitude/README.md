# GSE: offline attitude validation on EuRoC V1_01_easy

## What was measured

Two nonoverlapping 60-second windows of the recorded [ETH EuRoC MAV Vicon Room sequence](https://projects.asl.ethz.ch/datasets/euroc-mav/), starting about 10 and 75 seconds after the shared IMU/Vicon recording starts. Each ran with the recorded 200 Hz ADIS16448 gyroscope and every fifth raw Vicon orientation sample (about 20 Hz). Initialize from the first eligible Vicon pose and a zero-mean bias prior. Score only the other 4,800 raw Vicon orientations per window. This deliberately scores against held-out timestamps from the same tracker, not against a second instrument. No fitted registration against the scoring samples and no fused EuRoC state used. Both filters see identical inputs and scoring timestamps. The two artificial attitude-measurement dropouts per window are 15–18 s and 35–40 s. Gyro continues through both.

The ETH server returned HTTP 503 on the archive request. The exact requested sequence was read from a [pinned public mirror](https://huggingface.co/datasets/pepijn223/euroc-mirror/tree/d05bd6a). The downloader fetched only the four needed CSV/YAML members using HTTP ranges. Each member passed ZIP CRC verification; the experiment records a SHA-256 for each input. A checked-in [SHA-256 manifest](input-sha256.json) pins the four inputs at both download and replay. No raw data is included. Use the [official ETH Research Collection](https://doi.org/10.3929/ethz-b-000690084) for a local archive where available, or the pinned mirror. See the [published replay JSON](../../docs/assets/euroc-replay-results.json) for provenance and full metrics.

Frame: R_RS is raw Vicon marker attitude; body attitude is R_RB = R_RS R_BSᵀ using the supplied sensor extrinsics. Only the fixed decimal-rounded calibration rotation is projected to SO(3); the archived Vicon quaternions, filter output, and scoring curves are not fitted or realigned. Gyro axes are transformed to the body frame (identity for this calibration). Merge integer-nanosecond timestamps and use the last recorded gyro sample causally up to the next event. ETH notes limitations in Vicon/IMU synchronization.

## Results

Geodesic attitude RMSE in degrees, using the exact same held-out timestamps for each comparison:

| Window start | Nominal MEKF | Nominal UKF | Dropout MEKF | Dropout UKF | Gyro-only, no bias calibration |
|---|---:|---:|---:|---:|---:|
| +10 s | 0.4984 | 0.4984 | 0.5048 | 0.5048 | 71.97 |
| +75 s | 0.4189 | 0.4189 | 0.4291 | 0.4291 | 111.33 |

The gyro-only baseline is deliberately uncorrected after the first pose: it is illustrative, not a calibrated inertial competitor or an estimate of temperature effects. The MEKF and UKF differ by less than 0.00001° in full-window RMSE. Whole-window means obscure the interruption, so the MEKF's same-interval contrasts are shown below.

| Window start | Dropout interval | With all updates | Updates withheld |
|---|---|---:|---:|
| +10 s | 15–18 s | 0.458° | 0.555° |
| +10 s | 35–40 s | 0.622° | 0.661° |
| +75 s | 15–18 s | 0.455° | 0.500° |
| +75 s | 35–40 s | 0.447° | 0.544° |

Worst scored error in the two MEKF dropout runs was 2.04°. Compare the paired metrics in the summary rather than treating the 4,800 samples as independent statistical repetitions. Both windows come from one recording.

## Model and scope

The released simulation filter propagates angular rate using known applied torque; EuRoC does not supply that quantity. The offline experiment therefore uses **six-state kinematic MEKF and manifold UKF variants** (rotation and gyro bias). It does not directly validate the existing nine-state torque-driven filter or the previous C++ prototype. Propagation integrates Exp((gyro−bias)Δt). IMU angular white-noise density comes from the sensor YAML; the same 0.5° orientation update uncertainty and effective 2e−4 rad/s/√s bias diffusion are declared and held fixed for both windows and filters. The MEKF uses the right-error discrete Jacobian, a Joseph update and covariance chart reset. The UKF propagates 13 sigma points, computes a local rotation mean, and uses the same noise model. At score-only timestamps, reference attitude is used solely to compute the geodesic error. This is recorded-gyro plus optical motion-capture attitude validation with artificial missing updates, **not** camera processing, accelerometer fusion, independent camera/Vicon validation, a controlled temperature or axis-misalignment experiment, or hardware/controller deployment.

## Reproduce

Tested in Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0, PyYAML 6.0.3, Matplotlib 3.10.8. The original six checks covered the discrete Jacobian, process covariance, frame convention, constant-gyro update, exact integer clocks, and the recorded input/scoring split. The release also adds a test that a wrong archive is rejected without writing sensor files. The first window reproduced byte for byte. From the repository root, enter the experiment directory:

```bash
cd experiments/euroc-attitude
python -m pip install -r requirements.txt
python -B fetch.py
# For a local copy instead: python -B fetch.py --zip /path/to/V1_01_easy.zip
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -B -m unittest -v
python -B validate.py
python -B validate.py --offset-s 75 --out window75
python -B plot_results.py
```
