# Benchmark protocol and release boundaries

These are requirements adopted from the project brief. The implemented two-angle comparison is specified in paired_torus_protocol.md; broader release requirements below remain pending.

## Workloads and fair information

Use separate development smoke, pilot/tuning, and frozen final workloads. The original torus-demo command is smoke only, with one trajectory per condition and 50,000 separate iid noise pairs for sampler diagnostics. The new torus_benchmark command provides separate smoke/pilot/evaluation trial domains and four paired filters, as detailed in paired_torus_protocol.md. Do not treat correlated time samples as independent trials.

For later estimator comparisons, replay identical truth and measurements within each trial/condition. Supply the same physical prior, process assumptions, and available noise statistics, mapped into each method's coordinates. Full/diagonal covariance ablations must be separately labeled. Use a comparable tuning budget on tuning seeds and freeze choices for held-out evaluation. The current separate lambda conditions have different observation laws; no claim of algorithm superiority follows from comparing their residuals.

Start dimension experiments at n=2,8,32 by independent blocks of dependent pairs; explicitly identify this block structure. The current simulator accepts general dimension for deterministic replay, but the stochastic configuration and pair sampler are only two-dimensional. Fully coupled high-dimensional noise is not implemented.

For closed-loop comparisons, share exogenous streams/initial conditions but generate each run's measurements from its own resulting trajectory. Different controllers must not replay measurements from an incompatible trajectory.

## Metrics, failures, and uncertainty

Aim for 1,000 independent final trials per headline condition. If fewer are feasible, state the actual sample size and scope. Store raw per-trial metrics and configuration, source commit or hashes, package versions, RNG algorithm/states, hardware, precision, and solver settings. The initial command already stores the relevant available metadata. No solver settings exist yet.

Before final evaluation, define divergence thresholds and duration, numerical failure, missed deadlines, controller infeasibility, and task failure separately. Retain failed trials and disclose any success-conditioned metric. Report trial-level errors, quantiles, recovery, and uncertainty. Any bootstrap must resample independent trials, preserving algorithm pairing, with its exact interval procedure and limitations stated. The implemented torus comparison defines divergence/numerical failure and reports paired bootstrap and simultaneous bounded-mean intervals in paired_torus_protocol.md; controller-related outcomes and recovery-time benchmarks remain pending. The original sampler check thresholds are derived in noise_models.md.

For attitude, use the principal relative rotation angle with its proof and branch policy documented before implementing it. Uncertainty must use consistent local error coordinates, explicit singular-covariance handling, and linear solves. Gaussian chi-square/NEES reference laws are diagnostics unless their hypotheses actually hold. No calibration or closed-loop chance guarantee is implied by finite Monte Carlo samples.

## Latency and scaling

The provisional target is <1 ms for a defined filter step on named hardware after warm-up. Local torus filters now exist, but serial latency remains unmeasured. Record prediction, measurement update, combined step, MPC solve, and end-to-end loop separately when those workloads exist. Report median, p95, p99, observed maximum, deadline misses, and call counts; include workload and sensor schedule. Separate serial single-trajectory latency from batched Monte Carlo throughput. Record allocations, thread counts, precision, device, and transfer costs. JIT compilation and synchronization require separate treatment if JAX is later adopted. Empirical latency does not prove worst-case timing or production readiness.

## Control boundaries

First implement the rigid-body plant, sensors, and a simple controller; then nominal constrained MPC with feasible references, solver budgets, and logged failure/late-solve fallback. CasADi is the planned first MPC tool. Nominal MPC is not labeled stochastic MPC merely because its input estimate or plant is noisy.

Only a later explicit uncertainty-aware objective/constraint formulation qualifies as the stochastic-control milestone. Derive how estimation and disturbance uncertainty enter and propagate; specify sampling policy or approximation assumptions. Validate independently. Finite scenario evaluation alone is not a closed-loop chance-constraint guarantee. Keep invariant filtering, general geometric filtering, nominal MPC, and stochastic MPC as distinct claims.
