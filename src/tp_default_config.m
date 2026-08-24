function cfg = tp_default_config()
%TP_DEFAULT_CONFIG Validated model-free takeoff trajectory-planner settings.

cfg = struct();
cfg.version = 'standalone-three-stage-v1';

cfg.solver = struct();
cfg.solver.poly_order = 9;
cfg.solver.coeff_regularization = 1e-7;
cfg.solver.enforce_end_accel = true;
cfg.solver.enforce_end_jerk = false;
cfg.solver.end_accel_weight = 20;
cfg.solver.end_jerk_weight = 0.2;
cfg.solver.qp_algorithm = 'interior-point-convex';

cfg.constraints = struct();
cfg.constraints.n_check = 120;
cfg.constraints.h_shape_p = 1.1;
cfg.constraints.h_upper_margin = 0.25;
cfg.constraints.h_upper_progress_enable = false;
cfg.constraints.h_upper_progress_tau = 0.85;
cfg.constraints.h_upper_progress_ratio = 0.95;
cfg.constraints.h_upper_progress_power = 0.55;
cfg.constraints.gamma_max_deg = 65;
cfg.constraints.x_monotonic = true;
cfg.constraints.h_monotonic = true;
cfg.constraints.monotonic_velocity = true;
cfg.constraints.ax_min_initial = 0;
cfg.constraints.ax_min_frac = 0.12;
cfg.constraints.vx_min_late = 8;
cfg.constraints.vx_min_late_start_frac = 0.60;
cfg.constraints.slack_weight = 1e5;
cfg.constraints.slack_pass_tol = 1e-3;
cfg.constraints.constraint_tolerance = 1e-8;
cfg.constraints.optimality_tolerance = 1e-8;
cfg.constraints.max_iterations = 1000;

cfg.constraints.phase_height_profile_enable = true;
cfg.constraints.phase_height_tau = [0, 0.42, 0.64, 1];
cfg.constraints.phase_height_ratio = [0, 0.66, 0.69, 1];
cfg.constraints.phase_height_corridor_m = 1.24;
cfg.constraints.phase_height_tracking_weight = 200;
cfg.constraints.phase_height_rate_tracking_weight = 50;
cfg.constraints.phase_height_tracking_samples = 30;

cfg.audit = struct();
cfg.audit.n_eval = 1001;
cfg.audit.endpoint_tolerance = 1e-6;
cfg.audit.equality_residual_tolerance = 1e-6;
cfg.audit.sampled_hard_violation_tolerance = 5e-5;
cfg.audit.sampled_semantic_violation_tolerance = 1e-3;
cfg.audit.dense_hard_violation_tolerance = 2e-3;
cfg.audit.dense_semantic_violation_tolerance = 2e-3;
cfg.audit.active_margin_tolerance = 1e-5;
cfg.audit.active_multiplier_tolerance = 1e-8;
cfg.audit.boost_peak_height_rate_min_mps = 3.2;
cfg.audit.plateau_height_gain_max_m = 0.8;
cfg.audit.plateau_peak_height_rate_max_mps = 1.2;
cfg.audit.capture_peak_height_rate_min_mps = 1.5;

cfg.kkt = struct();
cfg.kkt.margin_tolerance = 1e-5;
cfg.kkt.multiplier_tolerance = 1e-3;
cfg.kkt.rank_tolerance = 1e-9;
cfg.kkt.position_max_error_m = 1e-2;
cfg.kkt.velocity_max_error_mps = 2e-2;
cfg.kkt.acceleration_max_error_mps2 = 3e-2;
cfg.kkt.objective_relative_error = 1e-5;
cfg.kkt.equality_residual = 1e-6;
cfg.kkt.hard_violation = 1e-6;
cfg.kkt.soft_violation = cfg.constraints.slack_pass_tol;
end
