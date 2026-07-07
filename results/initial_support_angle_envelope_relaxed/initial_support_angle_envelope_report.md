# Initial support angle envelope

- Scanned theta0: [20 25 30 35 40 45 50 55 60] deg.
- QP solver solved range, allowing soft slack: 30.0 to 60.0 deg on scanned grid.
- Strict no-slack QP semantic range: none in scanned grid.
- Current soft-QP semantic range: 55.0 to 60.0 deg on scanned grid.
- Raw realtime KKT preview agreement range: 55.0 to 60.0 deg on scanned grid.
- Closed-loop success range only: none in scanned grid.
- Soft-QP to raw realtime KKT preview range: 55.0 to 60.0 deg on scanned grid.
- Full closed-loop range: none in scanned grid.

Raw realtime KKT preview agreement criterion: RMSE x <= 1.00 m, RMSE h <= 1.00 m, max |h error| <= 1.80 m.

## Per-angle summary

| theta0 deg | soft QP | realtime KKT agreement | closed loop | realtime KKT RMSE h m | final h err m | fail reason |
|---:|:---:|:---:|:---:|---:|---:|---|
| 20.0 | 0 | 0 | 0 | 1.784 | -1.101 | qp_unsolved;realtime_kkt_qp_mismatch;closedloop_fail |
| 25.0 | 0 | 0 | 0 | 1.692 | -0.907 | qp_unsolved;realtime_kkt_qp_mismatch;closedloop_fail |
| 30.0 | 0 | 0 | 0 | 1.953 | -0.856 | qp_soft_slack_used;qp_semantic_fail;realtime_kkt_qp_mismatch;closedloop_fail |
| 35.0 | 0 | 0 | 0 | 1.368 | -0.797 | qp_soft_slack_used;qp_semantic_fail;realtime_kkt_qp_mismatch;closedloop_fail |
| 40.0 | 0 | 0 | 0 | 1.229 | -0.974 | qp_soft_slack_used;qp_semantic_fail;realtime_kkt_qp_mismatch;closedloop_fail |
| 45.0 | 0 | 0 | 0 | 1.403 | -0.715 | qp_soft_slack_used;qp_semantic_fail;realtime_kkt_qp_mismatch;closedloop_fail |
| 50.0 | 0 | 0 | 0 | 1.104 | -0.915 | qp_soft_slack_used;qp_semantic_fail;realtime_kkt_qp_mismatch;closedloop_fail |
| 55.0 | 1 | 1 | 0 | 0.826 | -1.032 | qp_soft_slack_used;closedloop_fail |
| 60.0 | 1 | 1 | 0 | 0.887 | -1.151 | qp_soft_slack_used;closedloop_fail |
