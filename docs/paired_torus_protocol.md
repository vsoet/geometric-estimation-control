# Paired torus benchmark protocol

Defined before running the new benchmark on 2 December 2026. This is a fixed-scenario comparison, not the roadmap's full final stress benchmark. The configuration is saved verbatim with every run and these protocol/derivation files are hashed in its metadata.

## Experimental design and information parity

Use n=2, dt=0.05 s, 200 transitions (10 s), center (pi-0.1,-pi+0.1), known rates (0.8,-0.6) rad/s, and independent prior errors uniform on [-0.35,0.35] rad. Process pairs have concentrations (16,16), lambda=0. Observation pairs have concentrations (4,8), with separate lambda=0 and lambda=0.8 conditions. These inherit the first smoke test's noise scale and branch-cut stress; no results from this benchmark were used to select them.

Compare wrapped_full, wrapped_diagonal, ordinary_full, ordinary_diagonal. Exact mathematical meanings and numerical covariance inputs are in filtering_derivations.md. All four replay the same truth, rates, initialization, and observations within each trial/condition. The two conditions also share truth/prior/process noise; their observations follow different joint laws and are not interchangeable. Process and observation laws are independent over ticks, and prior/process/observation streams are separate. No method receives the raw sampled disturbances or truth. Ideal noise covariances come from quadrature of the specified law, not fitted trial data. No covariance inflation, forgetting factor, grid search, or result-based tuning is performed: all methods have a zero tuning budget.

Three predeclared RNG domains provide smoke (8 trials), pilot (64), and evaluation (1,000) workloads. Their distinct split IDs prevent seed reuse; only smoke and pilot are used during development. Evaluation retains the specified scenario unchanged. It is held out from implementation checks, but it is not a final multi-condition or high-dimensional release. If future tuning occurs, use a new held-out evaluation domain afterward.

Each generator is PCG64 initialized by SeedSequence([stream, condition_index, trial, split_id, root_seed]). Streams: 0 prior, 1 process, 2 observations, 3 bootstrap. Prior/process use condition_index=0. Separate trial IDs implement the iid-trial assumption. Increasing trial count does not change existing trial realizations. Reusing a seed in different code/library versions is not a cross-version bitwise guarantee. Saved raw arrays include truth, noises, observations, estimates, and deterministic covariance schedules.

## Covariance schedule and computation

P recursion and gains depend on Q,R,P0 and observation ticks, not observation values. It follows by induction on the recursion that all trials and both innovation variants sharing a covariance assumption have the same schedule. Compute it once and replay states in a batch for throughput; tests compare this to independent serial predict/update calls. This is not a serial-latency measurement. No GPU, JIT, or compiled accelerator is used.

The first measurement is assimilated at tick 0 before process-noise addition. All 201 posterior errors, including tick 0, enter the primary score. The prior is independent of subsequent process and observation samples. Covariance symmetrization is logged; diagonal loading and regularization are prohibited. A numerical covariance failure is recorded and all affected trials receive the failure penalty. Input/configuration errors fail the command; they are not silently converted into successful trials.

## Metrics and failure accounting

For trial i, define r[k]=wrap(theta[k]-estimate[k]) and

    L_i = sqrt(sum_{k=0}^N sum_{j=1}^2 r_j[k]^2 / (2(N+1))).

The primary summary is mean_i L_i, not sqrt(mean_i L_i^2). Since every coordinate residual is in [-pi,pi), 0<=L_i<=pi. For numerical failure anywhere in a trial, use score S_i=pi and leave unavailable RMSE/NEES/coverage values missing. These are numerical-failure penalties, not fabricated errors. Report counts explicitly; successful-only statistics are labeled as conditional on numerical completion. A diverged but complete trial retains its actual score and is never dropped.

**Predeclared divergence event.** At least five consecutive posterior ticks have max_j |r_j[k]|>pi/2. The tick count is the definition (five samples span four dt intervals); do not relabel it as an exact 0.25 s continuous event. Divergence is counted among numerically complete trials, separately from numerical failure. Controllers, missed deadlines, and task failures do not exist in this estimator-only workload. No recovery-time result is defined for this first fixed scenario.

Also report trial-score p50/p95, completed-trial mean NEES, reference ellipsoid coverage, and the fraction of ticks where the raw representative innovation differs from the wrapped innovation (any coordinate magnitude >pi). All time summaries are first formed within a trial.

**NEES qualification.** Use q=r^T P^{-1}r, evaluated by a linear solve. If r were centered Gaussian with true SPD covariance P in these two coordinates, whitening would give a standard bivariate Gaussian: a linear transform with LL^T=P changes its density to exp(-|z|^2/2)/(2pi), by change of variables. Polar integration yields P(|z|^2<=t)=integral_0^{sqrt(t)} rho exp(-rho^2/2) d rho=1-exp(-t/2); integrating this tail gives E|z|^2=2. Thus the 95% reference cutoff is -2 log(0.05). Our actual principal errors are neither assumed Gaussian nor known to have covariance P. Reported mean NEES near 2 or coverage near .95 is a diagnostic, not proof of calibration. At relative error pi the chart sign is conventional; do not infer global covariance meaning there.

## Paired uncertainty

Predefine four contrasts per condition: ordinary_full minus wrapped_full, ordinary_diagonal minus wrapped_diagonal, wrapped_diagonal minus wrapped_full, ordinary_diagonal minus ordinary_full. Positive values favor the second method. Every contrast uses same-trial score differences, including any numerical-failure penalties.

For the approximate percentile bootstrap, draw 4,000 samples of N trial indices with replacement, average paired differences, and take quantiles alpha/2 and 1-alpha/2 with NumPy's default linear quantile interpolation (alpha=.05). The same resampled trial indices are used for all four contrasts in a condition. Resampling time samples would be invalid for this design and is not done. These are marginal, approximate bootstrap intervals with no asserted finite-sample coverage guarantee and no multiple-comparison adjustment. They are especially uninformative about rare events absent from the observed sample. Do not translate them into a global theorem.

For an additional finite-sample bound under the iid-trial model, a difference D_i=S_i(A)-S_i(B) is in [-pi,pi]. Apply the bounded-mean inequality proved in noise_models.md with range width 2pi. With m predeclared contrasts (here 8), the intervals

    mean(D) +/- 2pi sqrt(log(2m/alpha)/(2N))

simultaneously contain all expected differences with probability at least 1-alpha by the union bound. Clip endpoints to [-pi,pi], the known parameter range. This assertion is conditional on independent trials drawn from the declared model, including a deterministic failure-handling policy; PRNG behavior is not a proof of iid randomness. The intervals will often be too conservative to resolve small covariance effects. They are not bootstrap intervals and are reported separately. No concentration inequality is applied to correlated ticks as if they were independent.

## Artifacts, reproduction, and scope

Run `python -m geometric_estimation.experiments.torus_benchmark --config configs/torus_benchmark.json --split evaluation --output results/torus-evaluation` from the installed checkout; use a fresh output directory. Output: raw.npz, trials.csv, config.json, metrics.json, benchmark.png, report.md. `--replot RUN_DIRECTORY` regenerates the report/plot from saved output only. Metadata includes source/dependency hashes, protocol hashes, versions, RNG specification, and hardware/environment details. Report all numerical failures; the CLI exits nonzero if any occur.

Same-environment replay must reproduce raw arrays/metrics exactly; tests also enforce paired input reuse, independent/full-diagonal equivalence where expected, and serial/batched agreement to 1e-12. Cross-environment comparison uses documented numerical tolerances rather than a bitwise promise. Plot rendering may vary across versions.

The initial <1 ms target remains unmeasured by this batched benchmark. Serial prediction/update/combined latency, percentiles, maximum, deadlines, hardware/thread settings, and end-to-end work must be measured separately before a timing claim. No wall-clock completion time of this Monte Carlo runner is represented as serial filter latency. Geometric filtering, invariant filtering, nominal MPC, and stochastic MPC remain distinct workstreams; no claim in the last three categories follows from this benchmark.
