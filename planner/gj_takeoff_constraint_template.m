function cfg = gj_takeoff_constraint_template()
%GJ_TAKEOFF_CONSTRAINT_TEMPLATE Constraint set for realtime takeoff replanning.
%
% These values are the current "reasonable open-loop" constraint template.
% Realtime replanning reuses this template from the current aircraft state
% to the same terminal transition state.

cfg = struct();

cfg.poly_order = 9;
cfg.realtime_solver = 'fast-kkt';
cfg.coeff_regularization = 1e-7;
cfg.enforce_end_accel = true;
cfg.end_accel_weight = 20.0;
cfg.end_jerk_weight = 0.2;
cfg.qp_algorithm = 'active-set';

cfg.n_check = 4;
cfg.h_shape_p = 1.1;
cfg.h_upper_margin = 0.25;
cfg.h_upper_progress_enable = true;
cfg.h_upper_progress_tau = 0.85;
cfg.h_upper_progress_ratio = 0.95;
cfg.h_upper_progress_power = 0.55;
cfg.gamma_max_deg = 65;
cfg.x_monotonic = true;
cfg.h_monotonic = true;
cfg.ax_min_initial = 0;
cfg.ax_min_frac = 0.12;
cfg.vx_min_late = 8.0;
cfg.vx_min_late_start_ratio = 0.60;
cfg.slack_weight = 1e5;
cfg.slack_pass_tol = 1e-3;

cfg.total_time_s = 5.0;
cfg.min_horizon_s = 0.4;
cfg.command_preview_s = 0.05;
cfg.command_speed_floor_mps = 8.0;
cfg.theta_initial_deg = 40;
cfg.theta_min_deg = -6;
cfg.theta_max_deg = 65;
cfg.alpha_min_deg = -6;
cfg.alpha_max_deg = 85;

cfg.target = struct();
cfg.target.pf = [40, 0, -10];
cfg.target.vf = [10, 0, 0];
cfg.target.af = [2, 0, 0];
cfg.target.jf = [0, 0, 0];
cfg.target.h_f_m = 10;
cfg.target.x_f_m = 40;
cfg.target.V_f_mps = 10;
end
