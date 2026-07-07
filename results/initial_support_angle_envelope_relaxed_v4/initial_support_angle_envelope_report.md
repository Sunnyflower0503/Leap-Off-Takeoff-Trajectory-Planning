# Initial support angle envelope

- Scanned theta0: [30 35 40 45 50 55 60] deg.
- QP solver solved range, allowing soft slack: 30.0 to 60.0 deg on scanned grid.
- Strict no-slack QP semantic range: none in scanned grid.
- Current soft-QP semantic range: none in scanned grid.
- Raw realtime KKT preview agreement range: 30.0 to 60.0 deg on scanned grid.
- Closed-loop success range only: 40.0 deg only.
- Soft-QP to raw realtime KKT preview range: none in scanned grid.
- Full closed-loop range: none in scanned grid.

Raw realtime KKT preview agreement criterion: RMSE x <= 1.00 m, RMSE h <= 1.00 m, max |h error| <= 1.80 m.
KKT-QP fit score: 100 * max(0, 1 - path_RMSE / 2.00 m), where path_RMSE = RMS(sqrt(dx^2 + dh^2)); higher is better.

## Per-angle summary

| theta0 deg | soft QP | realtime KKT agreement | KKT path RMSE m | KKT fit score | closed loop | final x err m | final h err m | fail reason |
|---:|:---:|:---:|---:|---:|:---:|---:|---:|---|
| 30.0 | 0 | 1 | 0.761 | 62.0 | 0 | 0.916 | 0.012 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
| 35.0 | 0 | 1 | 0.765 | 61.8 | 0 | 0.816 | 0.010 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
| 40.0 | 0 | 1 | 0.876 | 56.2 | 1 | 0.257 | 0.001 | qp_soft_slack_used;qp_semantic_fail |
| 45.0 | 0 | 1 | 0.790 | 60.5 | 0 | 1.408 | 0.448 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
| 50.0 | 0 | 1 | 0.592 | 70.4 | 0 | 2.036 | 0.320 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
| 55.0 | 0 | 1 | 0.718 | 64.1 | 0 | 1.721 | 0.328 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
| 60.0 | 0 | 1 | 0.875 | 56.3 | 0 | 1.205 | 0.342 | qp_soft_slack_used;qp_semantic_fail;closedloop_fail |
