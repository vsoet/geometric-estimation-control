# Scenario MPC: paired simulation results

See [formulation and frozen protocol](../../docs/attitude_stochastic_mpc.md).
Serial, warmed decisions; all recorded calls count toward the timing summaries.
Tracking means are per completed run. Lower error and latency are better.

| Load | Controller | Slew RMSE (°) | Hold RMSE (°) | Settled / failed | Solve ms median/p95/p99/max | Decision ms median/p95/p99/max | Late / total | Fallbacks |
|---|---|---:|---:|---:|---:|---:|---:|---|
| iid | nominal | 2.44431 | 0.83666 | 12 / 0 | 7.23/21.86/34.04/60.54 | 7.27/21.90/34.10/60.57 | 6 / 7200 | Maximum_Iterations_Exceeded: 595 |
| iid | scenario | 2.44520 | 0.83925 | 12 / 0 | 14.21/29.92/42.83/78.34 | 14.24/29.96/42.86/78.43 | 27 / 7200 | Maximum_Iterations_Exceeded: 647, late_solution: 3 |
| constant | nominal | 3.28782 | 8.67631 | 2 / 0 | 28.29/45.14/56.56/73.24 | 28.33/45.19/56.60/73.32 | 171 / 7200 | Maximum_Iterations_Exceeded: 4051, late_solution: 3 |
| constant | scenario | 3.25599 | 8.67543 | 2 / 0 | 36.02/55.15/64.22/80.94 | 36.06/55.20/64.26/80.99 | 950 / 7200 | Maximum_Iterations_Exceeded: 4075, late_solution: 15 |

## Primary paired comparison

- iid: scenario minus nominal hold RMSE +0.002592° (12 pairs; 95% paired bootstrap interval [-0.000718, +0.007324]°).
  Applied limit violations: 0 nominal, 0 scenario.
- constant: scenario minus nominal hold RMSE -0.000880° (12 pairs; 95% paired bootstrap interval [-0.027720, +0.024754]°).
  Applied limit violations: 0 nominal, 0 scenario.

The small, simulated sample and machine-specific deadlines do not establish
physical robustness or real-time operation. The timer detects lateness after the
solve; timing-driven fallback may itself change tracking.
