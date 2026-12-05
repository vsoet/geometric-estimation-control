# Persistent-load diagnosis (working plan step 8)

The earlier stochastic comparison found that both nominal and scenario MPC
met the transient settling gate in only 2/12 archived constant-load cases.
This diagnostic changes no model, gains, reference, observer, solver
iteration cap, or archived result. It separates three factors: what state
the controller sees, which controller is used, and whether a late but
otherwise valid solution is discarded.

## Paired protocol

For each of the 12 frozen constant-load seeds, use the archived disturbance
and sensor innovations with the same initial conditions. The runner checks
input hashes against the original archive. Sensor observations are generated
on each run's own trajectory and are not expected to be identical.

| Feedback source | PD only | Nominal MPC with 50 ms policy | Nominal MPC with iteration cap only |
|---|---|---|---|
| Exact simulated state | recorded | recorded | recorded |
| Multiplicative EKF | recorded | recorded | recorded |

The iteration-only arm retains existing feasibility and failed-solver
fallback checks but does not discard a successful solve for elapsed wall
time. It still logs decisions over 50 ms for comparison. It is not a
real-time demonstration. MPC gets a discarded warm-up call per run. Calls
run serially; order reverses on alternating seeds. The pilot uses the lowest
archived seed passing the gate and the lowest failing it. Pilot timings are
not pooled with the full run.

The representative archived comparison reports first separation of at
least 0.1 degrees in pointing error, first torque saturation, first solver
iteration cap, first deadline exceedance, and first fallback. Different
archived seeds have different inputs from the first step, so that timeline is
descriptive, not causal. The full paired reruns compare policies at the
same seed.

The settling gate is the first one-second dwell within 2 degrees starting
no later than three seconds after the slew. It does not require staying in
band through the whole hold. The per-trial table also records hold RMSE,
last-five-second RMSE, fraction of hold outside the band, minimum applied
torque margin, saturation, and solver events. Rest-equilibrium torque
margin is computed from the torque needed to cancel the constant body
load at zero angular rate. Positive equilibrium margin is necessary
but does not establish feasibility during the slew or closed-loop
disturbance rejection.

## Reproduce

From the repository root, in the pinned environment:

```powershell
$env:PYTHONPATH = "src"
python -m geometric_estimation.experiments.persistent_load_diagnosis --pilot --output results/persistent-load-diagnosis-pilot
python -m geometric_estimation.experiments.persistent_load_diagnosis --output results/persistent-load-diagnosis
```

Output destinations must be new. The original benchmark remains in
`results/attitude-stochastic-mpc`. See the diagnostic output for
`archived_divergence.json`, `trials.csv`, `summary.json`, and per-trial
trajectory and solver logs.


## Verified results (4 December 2026)

The two-seed pilot passed. The full comparison completed all 72 runs,
six per archived seed, with 72 matched input hashes, no filter failures
and no applied torque-limit violations. The smallest rest-equilibrium
margin was 0.06995 N m.

| State fed to controller | Controller and fallback | Settled / 12 | Hold RMSE (deg) | Last-five-second RMSE (deg) | Applied time outside hold band* | Iteration-limit fallbacks / 7,200 | Decisions over 50 ms / 7,200 |
|---|---|---:|---:|---:|---:|---:|---:|
| Exact | PD | 12 | 0.486 | 0.466 | 0.0% | none | not timed |
| Exact | Nominal MPC, deadline | 12 | 0.547 | 0.101 | 3.6% | 458 | 0 |
| Exact | Nominal MPC, iteration only | 12 | 0.547 | 0.101 | 3.6% | 458 | 0 |
| EKF | PD | 1 | 9.924 | 13.769 | 98.0% | none | not timed |
| EKF | Nominal MPC, deadline | 2 | 8.684 | 11.901 | 96.5% | 4,058 | 123 |
| EKF | Nominal MPC, iteration only | 2 | 8.684 | 11.901 | 96.5% | 4,058 | 157 |

*Mean fraction of hold samples whose pointing error exceeds 2 degrees.

Removing the deadline-dependent fallback did not change the hold error
or settling for any pair; the deadline arm had no late-solution
fallbacks. All its observed deadline exceedances were already
iteration-cap events. With exact feedback MPC still used iteration
fallback on 6.4% of ticks, versus 56.4% with the EKF, but exact feedback
settled in all 12 tests. Bare PD, which has no solver or deadline, showed
the same deterioration with EKF feedback. Mean EKF attitude error over
the hold was 6.26 degrees in all three controller cells. In matched
comparisons, changing exact feedback to EKF raised mean hold error by
9.44 degrees with PD and by 8.14 degrees with either MPC policy;
switching EKF from PD to iteration-only MPC reduced it by 1.24 degrees.

The two illustrative archived traces separated by 0.1 degrees at
0.69 s. Both saturated on the initial tick; the first iteration-cap
fallback occurred at 6.60 s for seed 941001 (did not settle) and 7.80 s
for seed 941003 (passed the one-second gate but spent 92.3% of the hold
outside the band). Different loads and noise were present from the
start, so event ordering is not causal evidence.

**Step 9 direction:** test sensitivity to the omitted sustained load and
gyro-bias modeling in estimated feedback, against exact-state as an
oracle, before increasing filter dimension or changing the solver. The
evidence points to state information/model mismatch as the stronger
bottleneck for these trials, not torque infeasibility or deadline-only
fallback. This does not isolate gyro bias from disturbance modeling,
nor rule out a solver benefit under a different protocol.

