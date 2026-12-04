# Decision record

## 4 December 2026 — attitude EKF baselines

Choose an additive MRP chart with shadow switching and a rotation-matrix mean with right multiplicative errors. Use a shared physical prior, body-frame observation residual, stacked simultaneous update, event-step midpoint prediction and effective white acceleration model. Compare posteriors from identical saved measurements and torque inputs. Record a local-chart or numerical failure with its event and stop that replay. Keep posteriors and scoring data local and the compact results reproducible. [Equations and branch policy](attitude_ekf.md) · [Six-log comparison](../reports/project_report.md)

## 3 December 2026 — attitude sensors and replay

Use integer truth ticks for all joins. Generate each scheduled gyro and orientation reading before applying deterministic orientation outages. Separate random streams govern initial bias, bias increments, gyro errors and orientation errors. The applied torque takes effect after readings at its timestamp. Save estimator inputs in standalone archives, and bias/plant truth separately for scoring.

The original open-loop trajectory provides a disturbed three-axis test. A second torque-feasible, principal-axis slew supplies distinct moving and stationary outage cases. Its analytic solution checks the physical fixture. Per-tick noise scales and the 2–4 s and 12–14 s outages are pilot choices. The local distinguishability result conditions on fixed total torque, while an estimator receives the applied command. [Derivations](attitude_sensors.md) · [Results and replay contract](../reports/attitude_sensors.md)

## 3 December 2026 — open-loop attitude truth

Use 600 actuator intervals of 50 ms, with 20 truth substeps per interval. Store all states and each requested, clipped and disturbance torque separately. The 100 Hz audit grid and 400 Hz saved grid align to the actuator ticks by integer index. The open-loop excitation deliberately varies three axes and clips each during part of the pilot. The later 30° commanded slew belongs to the controller experiment. Inertia, torque levels and disturbance amplitudes are synthetic pilot settings with units in the [configuration and results](../reports/attitude_truth.md).

Use explicit midpoint for body rate and a right-multiplied exponential of the midpoint rate for orientation. Pair every refinement with the same sampled inputs. Compare with a separate adaptive solver in inertial momentum coordinates and with analytic free/forced cases. The configuration declares peak numerical budgets before the pilot runs. Recheck the budgets under later motions. Sensor noise, bias, observability and filter latency measurements have their own roadmap gates. [Physical model and accuracy derivation](mathematical_model.md)

## 2026-12-02: paired torus filter milestone

Implemented a 2x2 comparison: wrapped/ordinary innovations and full/diagonal covariance inputs. Ordinary innovations are explicitly a coordinate ablation, while the wrapped update is also the additive torus manifold correction; adding a separately named identical manifold algorithm would create a duplicate baseline. The linear gain, Joseph covariance, identity local reset, and joint-noise covariance are derived in filtering_derivations.md. No IEKF theorem, UKF, or global Gaussian posterior claim is imported.

Use an explicit independent uniform local prior of half width 0.35 rad, with analytically known covariance. Supply covariance moments from the specified ideal law using independently refined quadrature. The diagonal ablation drops cross terms in Q/R; P0 and all other information are identical. No method is tuned. Retain the first slice's process/measurement concentrations and rate/initial-center choices; reduce trajectory length to 200 transitions for a compact paired workload. These parameters were declared before the pilot and left unchanged for evaluation.

Separate smoke/pilot/evaluation seed domains; evaluation has 1,000 trials per noise condition. Share truth/process/prior across conditions, and share observations exactly across algorithms within each condition. Compute data-independent gain schedules once for batched throughput, independently checked against serial steps. Do not interpret this optimization as a serial-latency result.

Save all raw arrays and trial metrics, report numerical failures separately from a predeclared sustained angular-error event, and retain complete diverged runs in the primary error statistic. Use paired trial-level bootstrap intervals as approximate empirical uncertainty, and separately supply conservative simultaneous Hoeffding intervals with a proof. The small covariance effect is not presented as a distribution-free established improvement: its Hoeffding interval includes zero. Freeze and hash the protocol/derivations alongside source hashes. Preserve earlier outputs as historical snapshots, rather than rewriting them to match new source.

The evaluation and its rerun agree exactly in this environment. No code/parameter tuning was performed on the evaluation outcomes. SO(3), dimensions 8/32, broader noise/prior stress cases, latency, invariant filtering, nominal MPC, and stochastic MPC remain separate unfinished workstreams.

## 2026-12-02: scope and workspace

Read the entire parent project brief. No on-disk AGENTS.md was found in the workspace or checked ancestor directories; the user-supplied AGENTS.md requirement for proof/reference of nontrivial mathematical statements governs this work. The workspace initially contained the brief and an unrelated `tmp` directory. All project files, build temporaries, environment changes, and generated outputs for this implementation are inside `geometric-estimation-control`. No unrelated files were edited and nothing was published or sent externally.

The requested initial vertical slice is complete when its sampler, simulation, mathematical documentation, tests, plot, and metrics run. This is narrower than the entire roadmap's milestone 1, which also includes rotation operations. SO(3) operations remain an explicit open milestone item; the status must not claim that the entire milestone 1 or the estimation benchmark is complete.

## Reference implementation and environment

Use Python/NumPy/SciPy/Matplotlib and pytest, with the observed versions pinned. No CasADi, JAX, C++, Lie-group libraries, or notebook dependence yet. The known Python executable is used directly because the system aliases fail. A project-local venv reuses existing system/user numerical packages; its shared-package nature is recorded, rather than presented as an isolated clean install. The first pytest download failed in the restricted network environment; the authorized network-enabled installation succeeded. A Windows temporary-path-length build failure was resolved with `.tmp` inside this project.

No Git repository existed in the parent workspace. Do not initialize a repository encompassing other projects. Run metadata records a null commit and per-source SHA-256 hashes; creating a dedicated repository is optional later work. The exact dependency closure is pinned without silently upgrading packages. Matplotlib's pyparsing deprecation warnings remain visible. A clean environment and wheel-hash lock are useful later release gates, not claimed as verified now.

License choice is explicitly deferred until release preparation; there is no current license grant. The implementation is original project code using public NumPy/SciPy APIs; no filtering/reference-library source was copied. Read precise primary-reference passages before importing any later filtering or control methods. The circular sampler proofs are supplied locally and its implementation references are recorded in noise_models.md.

## Circular model and numerical inversion

Fix zero marginal origin, cut [-pi,pi), float64, and the brief's cosine copula. Negative lambda is supported and tested even though the example uses +0.8. Treat lambda as a density parameter, not a covariance coefficient. Both lambda=0 and nonzero cases use the same rejection/inversion implementation, so marginal numerical approximations are matched. The special kappa=0 case uses its analytic uniform quantile: an initial test exposed roughly 5.5e-14 median drift from unnecessary cumulative integration, motivating this exact limiting formula.

Use a piecewise linear numerical CDF, with a derived global exact-arithmetic CDF bound and separate adaptive quadrature audit. This is chosen over treating a black-box numerical quantile as exact. Table refinement is driven by the bound; default probability tolerance is 1e-6. Initially restrict kappa to [0,32] and cap table size; do not extrapolate validated numerical behavior to arbitrary concentrations. Tail CDF rounding is counted in the audit and interpolation explicitly skips zero-mass intervals. No global angular-quantile or certified floating point error bound is claimed.

Use fixed SeedSequence child indices and explicit PCG64 instances: 0 process, 1 independent observation, 2 dependent observation, 3 independent diagnostic, 4 dependent diagnostic. Saving initial/final RNG states and raw arrays enables replay. Changing the diagnostic sample count must not affect truth or observation streams; an integration test enforces this. These separate pseudorandom streams implement an independence assumption, not a proof of independent random physical processes.

## Configuration and interpretation

Choose 20 s of motion with a 0.05 s step, initial angles near opposite sides of the cut, and moderate visible noise. The process law is per-step; do not interpret its concentration as a continuous spectral density. Observation conditions share the same truth and marginal parameters but have different joint laws; they are not paired algorithm comparisons. Later algorithms within each condition must replay exactly the same observations.

Keep one-factor lambda comparisons; do not add unknown velocities, nonlinear phase coupling, all filters, or a controller during this correctness slice. Do not call raw-vs-wrapped sensor residuals estimator accuracy. Diagnostic sample size 50,000 counts iid noise pairs, not 50,000 trials. The one trajectory provides no headline uncertainty or robustness result. No timing claim is inferred from test wall times.

## Next decisions that require evidence

Derive the torus local-error estimators, specify prior/tuning/noise-information parity, and compute full and diagonal covariance inputs before a paired benchmark. Predeclare failure criteria and trial-level uncertainty procedures. Complete SO(3) primitives with a deliberate pi-branch policy before rigid-body propagation. Justify any invariant error construction from the actual augmented state dynamics. Choose a stochastic MPC formulation only after nominal control works. These are mathematical/engineering work items; none currently requires a user decision to continue local development.
