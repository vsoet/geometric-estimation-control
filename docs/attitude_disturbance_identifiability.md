# Constant body-load identifiability and sensor-only extension

This is an academic simulation with the released rigid-body plant, known inertia, reference and saturated body-torque commands. It does not cover hardware. On each deterministic analysis window treat both the unknown external body torque d and unknown gyro bias b as constant. The filter accommodates the configured small gyro-bias random walk; the identifiability calculation does not fit independent bias changes at each tick. If arbitrary hidden paths are allowed, a gyro trajectory can trade bias against rate and the rotational dynamics can then define a compensating time-varying load. The calculation below does not rule out that ambiguity.

## Sampled sensitivity

Use J for inertia, u for the known applied input, a(w,d)=J^(-1)(u+d-w cross Jw), and D(w)=J^(-1)(hat(Jw)-hat(w)J). The midpoint is v=w+(h/2)a(w,d), with sensitivities V_w=I+(h/2)D(w) and V_d=(h/2)J^(-1). The discrete update is w+=w+h a(v,d), R+=R Exp(hv). Thus the new rate has partials I+h D(v)V_w and h[J^(-1)+D(v)V_d]. In a right attitude tangent, its previous-attitude block is Exp(hv)^T, and the rate and load blocks are J_r(hv) h V_w and J_r(hv) h V_d. The bias and torque use identity propagation. Stack the product of these substep matrices at actual sample ticks: gyro rows select rate+bias; each orientation fix selects the right tangent at that sample. In finite differences the observation rotation is Log(R_nom^T R_perturbed) and applied inputs are replayed unperturbed. This is a conditional, local input-to-observation calculation, not a closed-loop observability theorem.

Scale columns by orientation 0.1 rad, rate 0.12 rad/s, bias 0.012 rad/s, and torque [0.003,0.003,0.002] Nm. Divide gyro and orientation rows by their measured-noise settings in the benchmark. Use a 1e-8 relative singular-value cutoff. For load alone also project off the nuisance column space (initial rotation, rate and bias) and compute the three residual singular values. That load sensitivity allows each initial nuisance state to adjust, unlike reading off a single column norm. These local singular values are not uncertainty intervals under process noise.

On the verified Step 9 constant-load trace (seed 943101, unchanged baseline), at 400 Hz truth, 100 Hz gyro, and 5 Hz orientation:

| Window | Fixes | Full rank / 12 | Smallest full singular value | Profiled load singular values |
|---|---:|---:|---:|---|
| Slew 2–4 s | 11 | 12 | 1.275 | 4.524, 2.334, 1.288 |
| Slew 0–6 s | 31 | 12 | 6.628 | 23.438, 13.244, 6.720 |
| Hold 12–14 s | 11 | 12 | 1.327 | 4.559, 3.569, 1.327 |
| Hold 12–18 s | 31 | 12 | 6.874 | 23.596, 18.472, 6.878 |
| Slew 2–4 s, gyro only | 0 | 9 | 0 | 3.696, 0.227, 0.103 |
| Slew 2–4 s, one extra fix | 1 | 12 | 0.0106 | 3.696, 0.227, 0.103 |
| Hold 12–14 s, gyro only | 0 | 9 | 0 | 1.257, 0.439, 0.154 |
| Hold 12–14 s, one extra fix | 1 | 12 | 0.0060 | 1.257, 0.439, 0.154 |

The maximum scaled observation Jacobian discrepancy against independent central differences of the existing truth simulator was 1.61e-8. The no-fix null directions are global initial attitude (gyro is unchanged by the left attitude action). One orientation fix anchors that freedom mathematically but leaves the weak load/rate/bias combinations essentially unchanged when initial attitude can adjust. The 2-second slew and hold excite different torque directions, but neither gyro-only segment is well conditioned across all axes. Regularly spaced fixes plus six seconds of data gave an informative case to justify a pilot. The solver evaluation therefore includes the archived 2–4 s orientation outage. The machine-readable file records entire spectra and weak directions. The all-dropped window is a separate sensitivity stress test (it also excludes the endpoint fix); the timed simulation uses the actual half-open outage.

## Frozen evaluation protocol

The candidate adds three body-load states to the same multiplicative EKF, with zero prior mean and diagonal prior variance from the frozen uniform load widths. The predictor alone adds its own estimated load to the applied input; the MPC model and selected policy are not modified. The update extends each observation with three zero columns, uses the Joseph form, and resets the attitude tangent while preserving the load/rate/bias cross-covariances. Zero and known synthetic-load replays check recovery and SPD covariance without giving the filter either true load. The baseline plus known-load oracle is a diagnostic, not a deployable estimator.

Two new development seeds compare constant (zero process variation) and slow (0.0002 Nm/sqrt(s)) options. Selection prefers successful dev runs, then lowest constant-load hold RMSE; the settings and criteria are frozen before touching eight fresh seeds. The held-out tests contain IID load, constant load, and constant load with the archived slew outage, with the existing MPC wall-clock deadline. Each arm receives the same bias, input-load, sensor-noise streams and availability mask with measurements generated from its own trajectory. All coordinates and time grids are archived. Torque error is scored against the simulated instantaneous disturbance and reported separately from pointing and gyro bias; the oracle's zero torque error is by construction, particularly under IID load.

The release screen follows Step 9: all eight successful matched pairs per cell; at least 0.25 degree improvement in mean hold RMSE under constant load, at most 0.10 degree regression under IID, no more torque violations or settling losses, mean fallback at most +2 percentage points, and filter and solver p95 ratios at most 1.15. These are simulated criteria, not hardware or safety requirements.

Evidence: [sampled sensitivity](../results/attitude-load-observability.json) and [evaluation](../results/attitude-disturbance-extension/report.md). Reproduce in new output locations using the corresponding `attitude_load_observability`, `attitude_disturbance_extension`, and `audit_attitude_disturbance_extension` experiment modules.
