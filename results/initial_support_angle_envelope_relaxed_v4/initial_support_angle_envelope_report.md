# Initial support angle envelope

- Scanned theta0: 40 deg.
- QP solver solved range, allowing soft slack: 40.0 deg only.
- Strict no-slack QP semantic range: none in scanned grid.
- Current soft-QP semantic range: none in scanned grid.
- Raw realtime KKT preview agreement range: 40.0 deg only.
- Closed-loop success range only: 40.0 deg only.
- Soft-QP to raw realtime KKT preview range: none in scanned grid.
- Full closed-loop range: none in scanned grid.

Raw realtime KKT preview agreement criterion: RMSE x <= 1.00 m, RMSE h <= 1.00 m, max |h error| <= 1.80 m.

## Per-angle summary

| theta0 deg | soft QP | realtime KKT agreement | closed loop | realtime KKT RMSE h m | final h err m | fail reason |
|---:|:---:|:---:|:---:|---:|---:|---|
| 40.0 | 0 | 1 | 1 | 0.737 | 0.001 | qp_soft_slack_used;qp_semantic_fail |
