# Scenario MPC: paired simulation results

See [formulation and frozen protocol](../../docs/attitude_stochastic_mpc.md).
Serial, warmed decisions; all recorded calls count toward the timing summaries.
Tracking means are per completed run. Lower error and latency are better.

| Load | Controller | Slew RMSE (°) | Hold RMSE (°) | Settled / failed | Solve ms median/p95/p99/max | Decision ms median/p95/p99/max | Late / total | Fallbacks |
|---|---|---:|---:|---:|---:|---:|---:|---|
| iid | nominal | 2.44431 | 0.83666 | 12 / 0 | 7.17/21.34/32.69/59.65 | 7.22/21.37/32.74/59.69 | 2 / 7200 | Maximum_Iterations_Exceeded: 595 |
| iid | scenario | 2.44481 | 0.83781 | 12 / 0 | 14.07/29.65/41.29/70.02 | 14.12/29.71/41.34/70.08 | 20 / 7200 | Maximum_Iterations_Exceeded: 645, late_solution: 1 |
| constant | nominal | 3.25599 | 8.67806 | 2 / 0 | 27.87/46.84/57.68/80.40 | 27.94/46.88/57.71/80.47 | 225 / 7200 | Maximum_Iterations_Exceeded: 4073, late_solution: 3 |
| constant | scenario | 3.25599 | 8.68399 | 2 / 0 | 35.20/55.51/65.43/96.85 | 35.24/55.55/65.51/96.93 | 892 / 7200 | Maximum_Iterations_Exceeded: 4058, late_solution: 22 |

## Primary paired comparison

- iid: scenario minus nominal hold RMSE +0.001146° (12 pairs; 95% paired bootstrap interval [-0.001040, +0.004484]°).
  Applied limit violations: 0 nominal, 0 scenario.
- constant: scenario minus nominal hold RMSE +0.005928° (12 pairs; 95% paired bootstrap interval [-0.026461, +0.041434]°).
  Applied limit violations: 0 nominal, 0 scenario.

The small, simulated sample and machine-specific deadlines do not establish
physical robustness or real-time operation. The timer detects lateness after the
solve; timing-driven fallback may itself change tracking.
