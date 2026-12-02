# Paired torus benchmark

Split: evaluation. Trials per condition: 1000. All four algorithms replay identical inputs, truth, and observations within each trial.

Mean error below is the mean trial coordinate RMSE, with pi penalty for numerical failure. Diverged but numerically complete trials are included. NEES and coverage are local Gaussian-reference diagnostics.

| Lambda | Algorithm | Mean score [rad] | p95 score | Numerical failures | Diverged completed | Mean NEES | Reference coverage |
|---|---|---:|---:|---:|---:|---:|---:|
| 0.0 | wrapped_full | 0.295585 | 0.324159 | 0 | 0 | 1.997972845164556 | 0.9494726368159204 |
| 0.0 | wrapped_diagonal | 0.295585 | 0.324159 | 0 | 0 | 1.997972845164556 | 0.9494726368159204 |
| 0.0 | ordinary_full | 0.898845 | 1.161626 | 0 | 908 | 19.43102746822891 | 0.6375920398009951 |
| 0.0 | ordinary_diagonal | 0.898845 | 1.161626 | 0 | 908 | 19.43102746822891 | 0.6375920398009951 |
| 0.8 | wrapped_full | 0.295180 | 0.324654 | 0 | 0 | 1.997805302893829 | 0.9460248756218906 |
| 0.8 | wrapped_diagonal | 0.295696 | 0.324942 | 0 | 0 | 1.9963551345814794 | 0.9468159203980099 |
| 0.8 | ordinary_full | 0.900855 | 1.157070 | 0 | 909 | 19.740403548871253 | 0.6359104477611941 |
| 0.8 | ordinary_diagonal | 0.900853 | 1.155132 | 0 | 911 | 19.511826543643313 | 0.6359452736318408 |

Positive contrasts favor the subtracted (second) algorithm. Bootstrap intervals are approximate and marginal; Hoeffding intervals control the stated family under the iid trial model.

| Lambda | Paired contrast | Mean difference [rad] | Approximate 95% bootstrap | Simultaneous 95% Hoeffding |
|---|---|---:|---|---|
| 0.0 | ordinary_full minus wrapped_full | 0.603260 | [0.593788, 0.612741] | [0.265825, 0.940694] |
| 0.0 | ordinary_diagonal minus wrapped_diagonal | 0.603260 | [0.593788, 0.612741] | [0.265825, 0.940694] |
| 0.0 | wrapped_diagonal minus wrapped_full | 0.000000 | [0.000000, 0.000000] | [-0.337435, 0.337435] |
| 0.0 | ordinary_diagonal minus ordinary_full | 0.000000 | [0.000000, 0.000000] | [-0.337435, 0.337435] |
| 0.8 | ordinary_full minus wrapped_full | 0.605674 | [0.596498, 0.614971] | [0.268240, 0.943109] |
| 0.8 | ordinary_diagonal minus wrapped_diagonal | 0.605158 | [0.595974, 0.614429] | [0.267723, 0.942592] |
| 0.8 | wrapped_diagonal minus wrapped_full | 0.000515 | [0.000349, 0.000647] | [-0.336919, 0.337950] |
| 0.8 | ordinary_diagonal minus ordinary_full | -0.000001 | [-0.000204, 0.000189] | [-0.337436, 0.337433] |

![Benchmark figure](benchmark.png)

Scope: fixed two-angle scenario; no invariant-filter, global Bayesian optimality, calibrated-posterior, controller, or serial-latency claim. Proofs and qualifications: docs/filtering_derivations.md and docs/paired_torus_protocol.md in the source checkout.
