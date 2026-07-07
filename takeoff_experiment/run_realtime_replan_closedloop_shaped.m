%% run_realtime_replan_closedloop_shaped.m
% 20 Hz receding-horizon 6DOF closed-loop validation for shaped endpoint-fast.
%
% This script does not track one preplanned full curve. Every replan period
% it rebuilds a 9th-order endpoint trajectory from the current 6DOF state to
% the fixed terminal transition state, then sends only the preview sample to
% the controller.

sweep_mode = exist('GJ_REALTIME_SWEEP_MODE', 'var') && GJ_REALTIME_SWEEP_MODE;
if ~sweep_mode
    clear; clc; close all;
    sweep_mode = false;
end

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear zx_fw_controller fw_attitude_control_law;

if exist('GJ_REALTIME_OUT_DIR', 'var') && ~isempty(GJ_REALTIME_OUT_DIR)
    out_dir = GJ_REALTIME_OUT_DIR;
else
    out_dir = fullfile(gj_dir, 'results', 'takeoff_realtime_replan_shaped_20hz');
end
fig_dir = fullfile(out_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

cfg = realtime_config();
if exist('GJ_REALTIME_TARGET_OVERRIDE', 'var') && ~isempty(GJ_REALTIME_TARGET_OVERRIDE)
    cfg = apply_target_override(cfg, GJ_REALTIME_TARGET_OVERRIDE);
end
cfg = apply_mission_shape_scheduler(cfg);
param = init_closedloop_param();
target = cfg.plan.target;

fprintf('===== Shaped endpoint-fast realtime replanning closed-loop =====\n');
fprintf('Target: x %.1f m, h %.1f m, Vf %.1f m/s, T %.2f s, theta0 %.1f deg\n', ...
    target.x_f_m, target.h_f_m, target.V_f_mps, cfg.plan.total_time_s, ...
    cfg.plan.theta_initial_deg);
fprintf('Mission shape: %s, Rx %.3f, Rh %.3f, slope %.3f\n', ...
    cfg.scheduler.task_type, cfg.scheduler.Rx, cfg.scheduler.Rh, cfg.scheduler.slope);
fprintf('Replan interval: %.2f s\n', cfg.replan_interval_s);

[sim, metrics] = run_realtime_case(cfg, param);
metrics_table = struct2table(metrics);
writetable(metrics_table, fullfile(out_dir, 'realtime_replan_shaped_metrics.csv'));
save(fullfile(out_dir, 'realtime_replan_shaped_log.mat'), 'cfg', 'param', 'sim', 'metrics');

plot_realtime_tracking(sim, metrics, fig_dir);
plot_realtime_actuators(sim, metrics, fig_dir);
plot_realtime_initial_mixing(sim, metrics, fig_dir);

disp(metrics_table);
fprintf('Saved: %s\n', fullfile(out_dir, 'realtime_replan_shaped_metrics.csv'));
fprintf('Saved figures to: %s\n', fig_dir);
fprintf('===== Shaped realtime replanning simulation complete =====\n');
if sweep_mode
    GJ_REALTIME_LAST_CFG = cfg;
    GJ_REALTIME_LAST_PARAM = param;
    GJ_REALTIME_LAST_SIM = sim;
    GJ_REALTIME_LAST_METRICS = metrics;
end

function cfg = realtime_config()
cfg = struct();
cfg.plan = gj_takeoff_constraint_template();
cfg.plan.realtime_solver = 'fast-kkt-shaped';
cfg.plan.total_time_s = 5.5;
cfg.plan.target.V_f_mps = 9.0;
cfg.plan.target.vf = [9.0, 0.0, 0.0];
cfg.plan.target.af = [1.0, 0.0, 0.0];
cfg.plan.min_horizon_s = 0.4;
cfg.plan.command_preview_s = 0.05;
cfg.plan.command_speed_floor_mps = 8.0;
cfg.plan.shape_h_tau = [0.78, 0.84];
cfg.plan.shape_h_ratio = [0.76, 0.82];
cfg.plan.shape_h_weight = [4.0e7, 4.0e7];
cfg.plan.shape_vx_enable = true;
cfg.plan.shape_vx_tau = 0.60;
cfg.plan.shape_vx_target_mps = 8.6;
cfg.plan.shape_vx_weight = 6.0e7;

cfg.replan_interval_s = 0.05;
cfg.sim_extra_s = 1.0;
cfg.release.thrust_accel_mps2 = 22.0;
cfg.release.initial_thrust_accel_mps2 = 20.0;

cfg.adapter.Va_min_mps = 2.0;
cfg.adapter.Va_command_floor_mps = 8.0;
cfg.adapter.throttle_base = 0.54;
cfg.adapter.h_gain = 0.085;
cfg.adapter.h_dot_gain = 0.24;
cfg.adapter.Va_gain = 0.020;
cfg.adapter.x_gain = 0.24;
cfg.adapter.vx_gain = 0.45;
cfg.adapter.x_throttle_gain = 0.032;
cfg.adapter.vx_throttle_gain = 0.040;
cfg.adapter.boost_amp = 0.42;
cfg.adapter.boost_tau_s = 1.2;
cfg.adapter.ax_ff_gain = 0.030;
cfg.adapter.ah_ff_gain = 0.010;

cfg.jump.phase_time_s = 2.0;
cfg.jump.phase_h_m = 6.0;
cfg.jump.theta_margin_deg = 8.0;
cfg.jump.theta_peak_deg = 50.0;
cfg.jump.theta_peak_time_ratio = 0.30;
cfg.jump.theta_hold_until_ratio = 0.40;
cfg.jump.theta_final_deg = 8.0;
cfg.jump.early_exit_margin_ratio = 0.10;
cfg.jump.early_exit_height_ratio = 0.85;
cfg.jump.protect_tau = 0.35;
cfg.jump.protect_height_ratio = 0.85;

cfg.recovery.enter_Va_mps = 7.5;
cfg.recovery.exit_Va_mps = 9.0;
cfg.recovery.theta_min_deg = 5.0;
cfg.recovery.theta_max_deg = 10.0;
cfg.recovery.Va_command_mps = 10.0;
cfg.recovery.moment_saturation_fraction = 0.98;
cfg.recovery.moment_saturation_time_s = 0.5;
cfg.recovery.theta_error_trigger_deg = 20.0;
cfg.task_recovery.similarity_fail_streak_enter = 5;
cfg.task_recovery.theta_max_deg = 35.0;
cfg.task_recovery.Va_min_mps = 10.0;
cfg.task_recovery.Va_max_mps = 11.0;
cfg.task_recovery.throttle_max_fraction = 0.82;
cfg.capture.theta_min_deg = 0.0;
cfg.capture.theta_max_deg = 12.0;
cfg.capture.Va_min_mps = 10.0;
cfg.capture.Va_max_mps = 11.0;
cfg.capture.throttle_max_fraction = 0.65;
cfg.terminal_refine.x_enter_ratio = 0.55;
cfg.terminal_refine.T_remain_enter_s = 2.0;
cfg.terminal_refine.dist_enter_x_ratio = 0.40;
cfg.terminal_refine.theta_min_deg = -5.0;
cfg.terminal_refine.theta_max_deg = 25.0;
cfg.terminal_refine.alpha_trim_deg = 8.0;
cfg.terminal_refine.Vx_min_mps = 6.0;
cfg.terminal_refine.Vx_max_mps = 8.0;
cfg.terminal_refine.hdot_min_mps = -3.0;
cfg.terminal_refine.hdot_max_mps = 5.0;
cfg.terminal_refine.Va_min_mps = 8.0;
cfg.terminal_refine.Va_max_mps = 12.0;
cfg.terminal_refine.Va_lower_delta_mps = 2.0;
cfg.terminal_refine.Va_upper_delta_mps = 0.25;
cfg.terminal_refine.kx = 0.8;
cfg.terminal_refine.kh = 1.2;
cfg.terminal_refine.kV = 0.5;
cfg.terminal_refine.ref_x_lead_max_m = 0.10;
cfg.terminal_refine.ref_h_lead_max_m = 0.25;
cfg.terminal_refine.path_speed_blend = 0.35;
cfg.terminal_refine.x_error_Va_gain = 2.0;
cfg.terminal_refine.throttle_base = 0.43;
cfg.terminal_refine.throttle_Va_gain = 0.08;
cfg.terminal_refine.throttle_min_fraction = 0.35;
cfg.terminal_refine.throttle_max_fraction = 0.80;
cfg.terminal_refine.height_lag_enter_m = 0.8;
cfg.terminal_refine.adaptive_enable_theta_deg = 45.0;
cfg.terminal_refine.height_lag_full_m = 2.2;
cfg.terminal_refine.height_lag_throttle_base = 0.56;
cfg.terminal_refine.height_lag_Va_lower_delta_mps = 0.5;
cfg.terminal_refine.height_lag_x_error_Va_gain = 0.1;
cfg.terminal_refine.height_lag_kh = 2.2;
cfg.terminal_refine.height_lag_hdot_max_mps = 6.5;
cfg.terminal_refine.height_lag_theta_max_deg = 38.0;
cfg.terminal_refine.height_lag_Vx_max_mps = 6.0;
cfg.terminal_refine.x_capture_enter_m = 15.0;
cfg.terminal_refine.x_capture_throttle_base = 0.42;
cfg.terminal_refine.x_capture_Va_lower_delta_mps = 0.3;
cfg.terminal_refine.x_capture_x_error_Va_gain = 3.5;
cfg.terminal_refine.x_capture_Vx_max_mps = 4.5;
cfg.terminal_refine.x_capture_theta_bias_deg = 8.0;

cfg.validator.n_eval = 90;
cfg.validator.late_ratio = 0.60;
cfg.validator.min_late_Va_mps = 8.0;
cfg.validator.height_75_max = 0.92;
cfg.validator.height_80_max = 0.95;
cfg.validator.h_upper_violation_max_m = 0.25;
cfg.validator.max_gamma_deg = 40.0;
cfg.validator.max_throttle = 0.95;
cfg.validator.max_pitch_moment_fraction = 0.8;
cfg.validator.similarity_fail_streak_reject = 5;
cfg.validator.min_dx_m = -1e-7;
cfg.validator.min_dh_m = -1e-7;
cfg.plan.validator = cfg.validator;

cfg.success.final_altitude_error_m = 0.5;
cfg.success.final_x_error_m = 0.5;
cfg.success.final_Va_min_mps = 8.5;
cfg.success.max_throttle = 0.95;
cfg.command.max_main_throttle = 0.95;
cfg.command.ref_h_rate_limit_mps = 8.0;
cfg.success.max_abs_elevon_deg = 30.0;
cfg.success.max_theta_error_deg = 45.0;
cfg.success.max_pitch_moment_fraction = 1.001;

cfg.scheduler.enabled = false;
cfg.scheduler.task_type = "nominal";
cfg.scheduler.Rx = 1.0;
cfg.scheduler.Rh = 1.0;
cfg.scheduler.slope = 1.0;
cfg.scheduler.progress_lag_margin = 0.08;
cfg.scheduler.progress_ahead_margin = 0.08;
cfg.scheduler.height_lead_margin = 0.10;
cfg.scheduler.lag_theta_delta_deg = 5.0;
cfg.scheduler.lag_kx_multiplier = 1.35;
cfg.scheduler.lag_Vx_boost_mps = 0.8;
cfg.scheduler.lag_hdot_max_scale = 0.75;
cfg.scheduler.ahead_Va_upper_delta_mps = 0.35;
cfg.scheduler.ahead_Vx_upper_delta_mps = 0.25;
cfg.scheduler.height_lead_hdot_max_scale = 0.55;
cfg.scheduler.height_lead_theta_max_deg = 16.0;
end

function cfg = apply_target_override(cfg, target_override)
target = cfg.plan.target;
if isfield(target_override, 'xf')
    target.x_f_m = target_override.xf;
    target.pf(1) = target_override.xf;
end
if isfield(target_override, 'hf')
    target.h_f_m = target_override.hf;
    target.pf(3) = -target_override.hf;
end
if isfield(target_override, 'Vf')
    target.V_f_mps = target_override.Vf;
    target.vf(1) = target_override.Vf;
end
if isfield(target_override, 'axf')
    target.af(1) = target_override.axf;
end
if isfield(target_override, 'ahf')
    target.af(3) = -target_override.ahf;
end
cfg.plan.target = target;
if isfield(target_override, 'T_task')
    cfg.plan.total_time_s = target_override.T_task;
end
if isfield(target_override, 'theta_initial_deg')
    cfg.plan.theta_initial_deg = target_override.theta_initial_deg;
end
end

function cfg = apply_mission_shape_scheduler(cfg)
x_f = max(cfg.plan.target.x_f_m, eps);
h_f = max(cfg.plan.target.h_f_m, eps);
cfg.scheduler.Rx = x_f / 40.0;
cfg.scheduler.Rh = h_f / 10.0;
cfg.scheduler.slope = (h_f / x_f) / (10.0 / 40.0);
is_short_low = cfg.scheduler.Rx < 0.95 || cfg.scheduler.Rh < 0.90;
is_long_high = cfg.scheduler.Rx > 1.05 || cfg.scheduler.Rh > 1.10;

if is_short_low
    cfg.scheduler.enabled = true;
    cfg.scheduler.task_type = "short_low";
    cfg.jump.early_exit_margin_ratio = 0.05;
    cfg.jump.protect_tau = 0.25;
    cfg.terminal_refine.x_enter_ratio = 0.65;
    cfg.terminal_refine.hdot_max_mps = min(cfg.terminal_refine.hdot_max_mps, 3.2);
    cfg.terminal_refine.Va_lower_delta_mps = 2.0;
    cfg.terminal_refine.Va_upper_delta_mps = 0.5;
    cfg.terminal_refine.throttle_max_fraction = min(cfg.terminal_refine.throttle_max_fraction, 0.58);
    cfg.scheduler.ahead_Va_upper_delta_mps = -0.4;
    cfg.scheduler.ahead_Vx_upper_delta_mps = -1.0;
    cfg.scheduler.height_lead_theta_max_deg = 14.0;
    if cfg.scheduler.slope <= 1.05 || cfg.scheduler.Rh < 0.90
        cfg.jump.theta_peak_deg = max(cfg.jump.theta_peak_deg - 5.0, cfg.plan.theta_initial_deg);
    else
        cfg.scheduler.task_type = "short_steep";
        cfg.jump.early_exit_margin_ratio = 0.10;
        cfg.jump.protect_tau = 0.35;
        cfg.terminal_refine.hdot_max_mps = 5.0;
        cfg.scheduler.ahead_Va_upper_delta_mps = 0.2;
        cfg.scheduler.ahead_Vx_upper_delta_mps = 0.0;
        cfg.scheduler.height_lead_theta_max_deg = 20.0;
    end
elseif is_long_high
    cfg.scheduler.enabled = true;
    cfg.scheduler.task_type = "long_high";
    cfg.terminal_refine.x_enter_ratio = 0.65;
    cfg.jump.early_exit_margin_ratio = min(cfg.jump.early_exit_margin_ratio, 0.08);
    cfg.scheduler.lag_kx_multiplier = 1.50;
    cfg.scheduler.lag_Vx_boost_mps = 1.2;
    cfg.scheduler.lag_hdot_max_scale = 0.65;
    cfg.scheduler.height_lead_hdot_max_scale = 0.50;
    cfg.scheduler.height_lead_theta_max_deg = 14.0;
else
    cfg.scheduler.enabled = false;
    cfg.scheduler.task_type = "nominal";
end
end

function param = init_closedloop_param()
param = init_param_zx_fw_ctrl();
param.ground.enable = true;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.38;
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.fw_gamma_max = 70 * param.D2R;
param.moment_max = [2.4; 3.4; 0.0];
param.K_theta = diag([8.0, 9.5, 0.2]);
param.K_omega_p = diag([10.0, 12.5, 0.2]);
end

function [sim, metrics] = run_realtime_case(cfg, param)
t_final = cfg.plan.total_time_s;
tspan = 0:param.ctrl_dt:(t_final + cfg.sim_extra_s);
n = numel(tspan);
terminal_idx = find(tspan >= t_final - 1e-9, 1, 'first');

X = zeros(13, n);
U = zeros(12, n);
theta = zeros(1, n);
roll = zeros(1, n);
yaw = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
theta_ref = nan(1, n);
roll_ref = nan(1, n);
yaw_ref = nan(1, n);
theta_profile_ref = nan(1, n);
jump_active = false(1, n);
Va_ref = nan(1, n);
gamma_ref = nan(1, n);
alpha_ref = nan(1, n);
kkt_preview_p_ref = nan(3, n);
kkt_preview_v_ref = nan(3, n);
kkt_preview_a_ref = nan(3, n);
kkt_preview_h_ref = nan(1, n);
kkt_preview_Va_ref = nan(1, n);
kkt_preview_path_speed = nan(1, n);
cmd_p_ref = nan(3, n);
cmd_v_ref = nan(3, n);
cmd_a_ref = nan(3, n);
cmd_h_ref = nan(1, n);
cmd_path_speed = nan(1, n);
pitch_delta = zeros(1, n);
pitch_priority_active = false(1, n);
pitch_moment_fraction = nan(1, n);
m_des_log = nan(3, n);
elevon_roll_contrib_deg = nan(2, n);
elevon_pitch_contrib_deg = nan(2, n);
elevon_yaw_contrib_deg = nan(2, n);
planner_time_s = nan(1, n);
planner_solve_time_s = nan(1, n);
validator_time_s = nan(1, n);
validator_fail = false(1, n);
plan_accept = false(1, n);
plan_reject = false(1, n);
mode_id = zeros(1, n);
fail_Va = false(1, n);
fail_h_upper = false(1, n);
fail_height_progress = false(1, n);
fail_gamma = false(1, n);
fail_throttle = false(1, n);
fail_moment = false(1, n);
fail_monotonic = false(1, n);
replan_id = zeros(1, n);
progress_lag = false(1, n);
progress_ahead = false(1, n);
height_lead = false(1, n);

X(1:3, 1) = [0; 0; 0];
X(4:6, 1) = [0; 0; 0];
X(7:10, 1) = eul2quat([0, deg2rad(cfg.plan.theta_initial_deg), 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

active_ref = [];
active_info = [];
active_traj = [];
active_plan_start_t = 0;
last_good_traj = [];
last_good_plan_start_t = 0;
next_replan_t = 0;
replan_count = 0;
accept_count = 0;
reject_count = 0;
recovery_count = 0;
capture_count = 0;
normal_count = 0;
terminal_refine_count = 0;
task_recovery_count = 0;
safety_recovery_count = 0;
similarity_fail_streak = 0;
moment_saturation_time_s = 0;
mode = "NORMAL";
jump_exit_time_s = NaN;
terminal_refine_start_time_s = NaN;
last_cmd_ref = [];

warmup_shaped_planner(tspan, X, theta(1), cfg, param);

for k = 1:n
    [theta(k), alpha(k), gamma(k), Va(k), roll(k), yaw(k)] = flight_metrics(X(:, k), param);

    if tspan(k) >= next_replan_t - 1e-9 || isempty(active_ref)
        state_now = state_from_sim(tspan, X, k, theta(k), cfg, param);
        [candidate_traj, ~, candidate_info] = replan_shaped_once(state_now, cfg.plan.target, cfg.plan, param);
        planner_time_s(k) = candidate_info.total_time_s;
        planner_solve_time_s(k) = candidate_info.solve_time_s;
        validator_time_s(k) = candidate_info.validator_time_s;
        validator_fail(k) = candidate_info.validator_failed;
        fail_Va(k) = candidate_info.fail_Va;
        fail_h_upper(k) = candidate_info.fail_h_upper;
        fail_height_progress(k) = candidate_info.fail_height_progress;
        fail_gamma(k) = candidate_info.fail_gamma;
        fail_throttle(k) = candidate_info.fail_throttle;
        fail_moment(k) = candidate_info.fail_moment;
        fail_monotonic(k) = candidate_info.fail_monotonic;
        if candidate_info.similarity_failed
            similarity_fail_streak = similarity_fail_streak + 1;
        else
            similarity_fail_streak = 0;
        end
        reject_candidate = candidate_info.safety_failed ...
            || similarity_fail_streak >= cfg.validator.similarity_fail_streak_reject;
        if ~reject_candidate || isempty(last_good_traj)
            active_traj = candidate_traj;
            active_plan_start_t = tspan(k);
            last_good_traj = candidate_traj;
            last_good_plan_start_t = tspan(k);
            active_info = candidate_info;
            accept_count = accept_count + 1;
            plan_accept(k) = true;
        else
            active_traj = last_good_traj;
            active_plan_start_t = last_good_plan_start_t;
            reject_count = reject_count + 1;
            plan_reject(k) = true;
        end
        replan_count = replan_count + 1;
        next_replan_t = tspan(k) + cfg.replan_interval_s;
    end

    active_ref = ref_from_active_plan(active_traj, active_plan_start_t, ...
        tspan(k), theta(k), cfg.plan, param);
    kkt_preview_p_ref(:, k) = active_ref.p_d(:);
    kkt_preview_v_ref(:, k) = active_ref.v_d(:);
    kkt_preview_a_ref(:, k) = active_ref.a_d(:);
    kkt_preview_h_ref(k) = active_ref.h_d;
    kkt_preview_Va_ref(k) = active_ref.Va_d;
    if isfield(active_ref, 'path_speed_mps')
        kkt_preview_path_speed(k) = active_ref.path_speed_mps;
    end
    ref_k = controller_ref(active_ref, X(:, k), tspan(k), Va(k), cfg, param);
    theta_profile_ref(k) = openloop_theta_profile(tspan(k), cfg);
    jump_active(k) = is_jump_phase(tspan(k), X(1, k), -X(3, k), cfg);
    if isnan(jump_exit_time_s) && ~jump_active(k) && tspan(k) > 0
        jump_exit_time_s = tspan(k);
    end
    mode = update_mode(mode, Va(k), similarity_fail_streak, ...
        moment_saturation_time_s, theta_ref_error_for_mode(theta, theta_ref, k), ...
        jump_active(k), cfg);
    [ref_k, mode] = apply_mode_ref(ref_k, X(:, k), Va(k), tspan(k), mode, cfg, param);
    [ref_k, progress_flags] = apply_progress_scheduler_ref(ref_k, X(:, k), ...
        Va(k), tspan(k), mode, cfg);
    ref_k = smooth_command_ref(ref_k, last_cmd_ref, cfg, param);
    last_cmd_ref = ref_k;
    progress_lag(k) = progress_flags.lag;
    progress_ahead(k) = progress_flags.ahead;
    height_lead(k) = progress_flags.height_lead;
    if mode == "SAFETY_RECOVERY"
        safety_recovery_count = safety_recovery_count + 1;
        recovery_count = recovery_count + 1;
        mode_id(k) = 2;
    elseif mode == "TASK_RECOVERY"
        task_recovery_count = task_recovery_count + 1;
        mode_id(k) = 3;
    elseif mode == "CAPTURE"
        capture_count = capture_count + 1;
        mode_id(k) = 4;
    elseif mode == "TERMINAL_REFINE"
        terminal_refine_count = terminal_refine_count + 1;
        if isnan(terminal_refine_start_time_s)
            terminal_refine_start_time_s = tspan(k);
        end
        mode_id(k) = 5;
    else
        normal_count = normal_count + 1;
        mode_id(k) = 1;
    end
    theta_ref(k) = ref_k.theta_d;
    Va_ref(k) = ref_k.Va_d;
    gamma_ref(k) = ref_k.gamma_d;
    alpha_ref(k) = ref_k.alpha_d;
    cmd_p_ref(:, k) = ref_k.p_d(:);
    cmd_v_ref(:, k) = ref_k.v_d(:);
    cmd_a_ref(:, k) = ref_k.a_d(:);
    cmd_h_ref(k) = ref_k.h_d;
    if isfield(ref_k, 'path_speed_mps')
        cmd_path_speed(k) = ref_k.path_speed_mps;
    end
    replan_id(k) = replan_count;

    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref_k, param);
    u(1:8) = min(u(1:8), cfg.command.max_main_throttle);
    U(:, k) = u;
    if isfield(dbg.alloc, 'pitch_throttle_delta')
        pitch_delta(k) = dbg.alloc.pitch_throttle_delta;
    end
    if isfield(dbg.alloc, 'pitch_priority_active')
        pitch_priority_active(k) = dbg.alloc.pitch_priority_active;
    end
    if isfield(dbg, 'm_des')
        m_des_log(:, k) = dbg.m_des(:);
        pitch_moment_fraction(k) = abs(dbg.m_des(2)) / max(param.moment_max(2), eps);
    end
    if isfield(dbg, 'phi_cmd')
        roll_ref(k) = dbg.phi_cmd;
    end
    if isfield(dbg, 'chi_d')
        yaw_ref(k) = dbg.chi_d;
    end
    mix_dbg = elevon_mixing_diagnostic(dbg, param);
    elevon_roll_contrib_deg(:, k) = mix_dbg.roll_deg;
    elevon_pitch_contrib_deg(:, k) = mix_dbg.pitch_deg;
    elevon_yaw_contrib_deg(:, k) = mix_dbg.yaw_deg;
    if pitch_moment_fraction(k) >= cfg.recovery.moment_saturation_fraction
        moment_saturation_time_s = moment_saturation_time_s + param.ctrl_dt;
    else
        moment_saturation_time_s = 0;
    end

    if k == n
        break;
    end
    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], X(:, k));
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, max(end - 1, 1));
pitch_moment_fraction(end) = pitch_moment_fraction(max(end - 1, 1));
m_des_log(:, end) = m_des_log(:, max(end - 1, 1));
elevon_roll_contrib_deg(:, end) = elevon_roll_contrib_deg(:, max(end - 1, 1));
elevon_pitch_contrib_deg(:, end) = elevon_pitch_contrib_deg(:, max(end - 1, 1));
elevon_yaw_contrib_deg(:, end) = elevon_yaw_contrib_deg(:, max(end - 1, 1));

h = -X(3, :);
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
terminal_range = 1:terminal_idx;
late_range = find(tspan >= cfg.validator.late_ratio * t_final & tspan <= t_final + 1e-9);
main_u = U(1:8, :);
elevon_deg = rad2deg(U(11:12, :));
theta_error_deg = rad2deg(theta - theta_ref);
roll_error_deg = rad2deg(wrap_to_pi_local(roll - roll_ref));
yaw_error_deg = rad2deg(wrap_to_pi_local(yaw - yaw_ref));

metrics = struct();
metrics.tracking_success = false;
metrics.final_altitude_error_m = h(terminal_idx) - h_target;
metrics.final_x_error_m = X(1, terminal_idx) - x_target;
metrics.final_Va_mps = Va(terminal_idx);
metrics.final_Va_error_mps = Va(terminal_idx) - cfg.plan.target.V_f_mps;
metrics.final_x_over_xf = X(1, terminal_idx) / max(x_target, eps);
metrics.final_h_over_hf = h(terminal_idx) / max(h_target, eps);
metrics.min_Va_mps = min(Va(late_range));
metrics.min_all_Va_mps = min(Va(terminal_range));
metrics.h_at_xf_m = interp1(X(1, terminal_range), h(terminal_range), x_target, 'linear', 'extrap');
metrics.Va_at_xf_mps = interp1(X(1, terminal_range), Va(terminal_range), x_target, 'linear', 'extrap');
metrics.h_at_x40_m = metrics.h_at_xf_m;
metrics.Va_at_x40_mps = metrics.Va_at_xf_mps;
metrics.max_theta_error_deg = max(abs(theta_error_deg(terminal_range)));
metrics.max_throttle = max(main_u(:));
metrics.max_pitch_moment_fraction = max(pitch_moment_fraction, [], 'omitnan');
metrics.mean_planner_time_s = mean(planner_time_s, 'omitnan');
metrics.max_planner_time_s = max(planner_time_s, [], 'omitnan');
metrics.mean_planner_solve_time_s = mean(planner_solve_time_s, 'omitnan');
metrics.max_planner_solve_time_s = max(planner_solve_time_s, [], 'omitnan');
metrics.mean_validator_time_s = mean(validator_time_s, 'omitnan');
metrics.max_validator_time_s = max(validator_time_s, [], 'omitnan');
metrics.validator_fail_count = sum(validator_fail, 'omitnan');
metrics.accept_count = accept_count;
metrics.reject_count = reject_count;
metrics.recovery_count = recovery_count;
metrics.safety_recovery_count = safety_recovery_count;
metrics.task_recovery_count = task_recovery_count;
metrics.capture_count = capture_count;
metrics.terminal_refine_count = terminal_refine_count;
metrics.normal_count = normal_count;
metrics.fail_Va_count = sum(fail_Va, 'omitnan');
metrics.fail_h_upper_count = sum(fail_h_upper, 'omitnan');
metrics.fail_height_progress_count = sum(fail_height_progress, 'omitnan');
metrics.fail_gamma_count = sum(fail_gamma, 'omitnan');
metrics.fail_throttle_count = sum(fail_throttle, 'omitnan');
metrics.fail_moment_count = sum(fail_moment, 'omitnan');
metrics.fail_monotonic_count = sum(fail_monotonic, 'omitnan');
metrics.replan_count = replan_count;
metrics.final_h_m = h(terminal_idx);
metrics.final_x_m = X(1, terminal_idx);
metrics.max_abs_elevon_deg = max(abs(elevon_deg(:)));
metrics.liftoff_time_s = first_liftoff_time(tspan, h);
metrics.jump_exit_time_s = jump_exit_time_s;
metrics.terminal_refine_start_time_s = terminal_refine_start_time_s;
metrics.scheduler_task_type = cfg.scheduler.task_type;
metrics.scheduler_Rx = cfg.scheduler.Rx;
metrics.scheduler_Rh = cfg.scheduler.Rh;
metrics.scheduler_slope = cfg.scheduler.slope;
metrics.progress_lag_count = sum(progress_lag);
metrics.progress_ahead_count = sum(progress_ahead);
metrics.height_lead_count = sum(height_lead);
metrics.tracking_success = ...
    abs(metrics.final_altitude_error_m) < cfg.success.final_altitude_error_m ...
    && abs(metrics.final_x_error_m) < cfg.success.final_x_error_m ...
    && metrics.final_Va_mps > cfg.success.final_Va_min_mps ...
    && metrics.max_throttle <= cfg.success.max_throttle;

sim = struct();
sim.t = tspan;
sim.X = X;
sim.U = U;
sim.h_m = h;
sim.x_over_xf = X(1, :) ./ max(x_target, eps);
sim.h_over_hf = h ./ max(h_target, eps);
sim.x_target_m = x_target;
sim.h_target_m = h_target;
sim.theta_deg = rad2deg(theta);
sim.roll_deg = rad2deg(roll);
sim.yaw_deg = rad2deg(yaw);
sim.theta_ref_deg = rad2deg(theta_ref);
sim.roll_ref_deg = rad2deg(roll_ref);
sim.yaw_ref_deg = rad2deg(yaw_ref);
sim.theta_profile_ref_deg = theta_profile_ref;
sim.jump_active = jump_active;
sim.kkt_preview_p_ref_ned = kkt_preview_p_ref;
sim.kkt_preview_v_ref_ned = kkt_preview_v_ref;
sim.kkt_preview_a_ref_ned = kkt_preview_a_ref;
sim.kkt_preview_x_ref_m = kkt_preview_p_ref(1, :);
sim.kkt_preview_h_ref_m = kkt_preview_h_ref;
sim.kkt_preview_Va_ref_mps = kkt_preview_Va_ref;
sim.kkt_preview_path_speed_mps = kkt_preview_path_speed;
sim.cmd_p_ref_ned = cmd_p_ref;
sim.cmd_v_ref_ned = cmd_v_ref;
sim.cmd_a_ref_ned = cmd_a_ref;
sim.cmd_x_ref_m = cmd_p_ref(1, :);
sim.cmd_h_ref_m = cmd_h_ref;
sim.cmd_path_speed_mps = cmd_path_speed;
sim.theta_error_deg = theta_error_deg;
sim.roll_error_deg = roll_error_deg;
sim.yaw_error_deg = yaw_error_deg;
sim.alpha_deg = rad2deg(alpha);
sim.alpha_ref_deg = rad2deg(alpha_ref);
sim.gamma_deg = rad2deg(gamma);
sim.gamma_ref_deg = rad2deg(gamma_ref);
sim.Va_mps = Va;
sim.Va_ref_mps = Va_ref;
sim.main_u = main_u;
sim.elevon_deg = elevon_deg;
sim.pitch_delta = pitch_delta;
sim.pitch_priority_active = pitch_priority_active;
sim.pitch_moment_fraction = pitch_moment_fraction;
sim.m_des_Nm = m_des_log;
sim.elevon_roll_contrib_deg = elevon_roll_contrib_deg;
sim.elevon_pitch_contrib_deg = elevon_pitch_contrib_deg;
sim.elevon_yaw_contrib_deg = elevon_yaw_contrib_deg;
sim.planner_time_s = planner_time_s;
sim.planner_solve_time_s = planner_solve_time_s;
sim.validator_time_s = validator_time_s;
sim.validator_fail = validator_fail;
sim.fail_Va = fail_Va;
sim.fail_h_upper = fail_h_upper;
sim.fail_height_progress = fail_height_progress;
sim.fail_gamma = fail_gamma;
sim.fail_throttle = fail_throttle;
sim.fail_moment = fail_moment;
sim.fail_monotonic = fail_monotonic;
sim.plan_accept = plan_accept;
sim.plan_reject = plan_reject;
sim.mode_id = mode_id;
sim.replan_id = replan_id;
sim.progress_lag = progress_lag;
sim.progress_ahead = progress_ahead;
sim.height_lead = height_lead;
sim.terminal_idx = terminal_idx;
end

function [traj, ref, info] = replan_shaped_once(state_now, target, cfg, param)
t_start = tic;
p0 = rowvec(state_now.p_ned);
v0 = rowvec(state_now.v_ned);
a0 = rowvec(state_now.a_ned);
j0 = rowvec(state_now.j_ned);
t_now = state_now.t;
theta_now_deg = state_now.theta_deg;
pf = rowvec(target.pf);

T_remain = max(cfg.total_time_s - t_now, cfg.min_horizon_s);
preview_t = min(max(cfg.command_preview_s, eps), 0.25 * T_remain);

opts = struct();
opts.v0 = v0;
opts.a0 = a0;
opts.j0 = j0;
opts.vf = rowvec(target.vf);
opts.af = rowvec(target.af);
opts.jf = rowvec(target.jf);
opts.poly_order = cfg.poly_order;
opts.coeff_regularization = cfg.coeff_regularization;
opts.shape_h_tau = cfg.shape_h_tau;
opts.shape_h_ratio = cfg.shape_h_ratio;
opts.shape_h_weight = cfg.shape_h_weight;
opts.shape_vx_enable = cfg.shape_vx_enable;
opts.shape_vx_tau = cfg.shape_vx_tau;
opts.shape_vx_target_mps = cfg.shape_vx_target_mps;
opts.shape_vx_weight = cfg.shape_vx_weight;

t_solve = tic;
traj = gj_solve_min_snap_endpoint_fast_shaped(p0, pf, T_remain, opts);
solve_time_s = toc(t_solve);
sample = gj_eval_traj(traj, preview_t);
ref = make_command_ref(sample, cfg, param, theta_now_deg);
t_core = toc(t_start);
t_validator = tic;
validator = validate_shaped_traj(traj, cfg, param);

info = validator;
info.exitflag = 1;
info.total_time_s = t_core;
info.solve_time_s = solve_time_s;
info.validator_time_s = toc(t_validator);
info.preview_t = preview_t;
info.T_remain = T_remain;
end

function ref = ref_from_active_plan(traj, plan_start_t, t_now, theta_now, cfg, param)
local_t = (t_now - plan_start_t) + cfg.command_preview_s;
local_t = min(max(local_t, eps), traj.durations);
sample = gj_eval_traj(traj, local_t);
ref = make_command_ref(sample, cfg, param, rad2deg(theta_now));
end

function mode = update_mode(mode, Va_now, similarity_fail_streak, ...
    moment_saturation_time_s, theta_error_deg, in_jump_phase, cfg)
if in_jump_phase
    mode = "NORMAL";
    return;
end

safety_trigger = Va_now < cfg.recovery.enter_Va_mps ...
    || (moment_saturation_time_s > cfg.recovery.moment_saturation_time_s ...
        && abs(theta_error_deg) > cfg.recovery.theta_error_trigger_deg);

if mode == "SAFETY_RECOVERY"
    if Va_now > cfg.recovery.exit_Va_mps
        mode = "CAPTURE";
    end
elseif safety_trigger
    mode = "SAFETY_RECOVERY";
elseif similarity_fail_streak >= cfg.task_recovery.similarity_fail_streak_enter
    mode = "TASK_RECOVERY";
elseif mode == "TASK_RECOVERY" && similarity_fail_streak == 0
    mode = "NORMAL";
end
end

function [ref, mode] = apply_mode_ref(ref, x, Va_now, t_now, mode, cfg, param)
h = -x(3);
h_target = -cfg.plan.target.pf(3);
in_jump = is_jump_phase(t_now, x(1), h, cfg);
if ~in_jump && mode ~= "SAFETY_RECOVERY" && is_terminal_refine_phase(x, t_now, cfg)
    mode = "TERMINAL_REFINE";
elseif ~in_jump && h > h_target + 0.5
    mode = "CAPTURE";
end

if mode == "SAFETY_RECOVERY"
    theta_deg = rad2deg(ref.theta_d);
    theta_deg = min(max(theta_deg, cfg.recovery.theta_min_deg), cfg.recovery.theta_max_deg);
    ref.theta_d = deg2rad(theta_deg);
    ref.Va_d = max(ref.Va_d, cfg.recovery.Va_command_mps);
    ref.h_d = h;
    ref.h_dot_d = 0;
    if isfield(ref, 'p_d') && numel(ref.p_d) >= 3
        ref.p_d(3) = -h;
    end
    ref.throttle_d = param.fw_throttle_max;
elseif mode == "TASK_RECOVERY"
    theta_deg = rad2deg(ref.theta_d);
    theta_deg = min(theta_deg, cfg.task_recovery.theta_max_deg);
    ref.theta_d = deg2rad(theta_deg);
    ref.Va_d = min(max(ref.Va_d, cfg.task_recovery.Va_min_mps), cfg.task_recovery.Va_max_mps);
    if isfield(ref, 'throttle_d')
        ref.throttle_d = min(ref.throttle_d, cfg.task_recovery.throttle_max_fraction * param.fw_throttle_max);
    end
elseif mode == "CAPTURE"
    theta_deg = capture_theta_command_deg(x, cfg);
    ref.theta_d = deg2rad(theta_deg);
    ref.Va_d = min(max(ref.Va_d, cfg.capture.Va_min_mps), cfg.capture.Va_max_mps);
    hdot_capture = capture_height_rate_command(x, cfg);
    ref.h_d = advance_toward(h, h_target, abs(hdot_capture) * cfg.plan.command_preview_s);
    ref.h_dot_d = hdot_capture;
    if isfield(ref, 'p_d') && numel(ref.p_d) >= 3
        ref.p_d(3) = -ref.h_d;
    end
    if isfield(ref, 'v_d') && numel(ref.v_d) >= 3
        ref.v_d(3) = -hdot_capture;
    end
    if isfield(ref, 'throttle_d')
        ref.throttle_d = min(ref.throttle_d, cfg.capture.throttle_max_fraction * param.fw_throttle_max);
    end
elseif mode == "TERMINAL_REFINE"
    ref = terminal_refine_ref(ref, x, Va_now, t_now, cfg, param);
end

if in_jump
    theta_floor_deg = jump_theta_floor_deg(t_now, x(1), h, cfg);
    theta_cap_deg = jump_theta_cap_deg(t_now, x(1), h, cfg);
    theta_deg = min(max(rad2deg(ref.theta_d), theta_floor_deg), theta_cap_deg);
    ref.theta_d = deg2rad(theta_deg);
end
end

function yes = is_jump_phase(t_now, x_pos, h, cfg)
[ahead_by_m, high_ratio, margin_m] = jump_height_lead(x_pos, h, cfg);
sx = min(max(x_pos / max(cfg.plan.target.pf(1), eps), 0), 1.5);
sh = h / max(-cfg.plan.target.pf(3), eps);
height_progress_lead = sh > sx + cfg.scheduler.height_lead_margin;
early_exit = ahead_by_m > margin_m ...
    || high_ratio > cfg.jump.early_exit_height_ratio ...
    || (cfg.scheduler.enabled && height_progress_lead);
x_f = max(cfg.plan.target.pf(1), eps);
h_f = max(-cfg.plan.target.pf(3), eps);
tau = t_now / max(cfg.plan.total_time_s, eps);
sx = x_pos / x_f; %#ok<NASGU>
sh = h / h_f;
jump_protect = tau < cfg.jump.protect_tau && sh < cfg.jump.protect_height_ratio;
yes = ~early_exit && jump_protect;
end

function theta_deg = jump_theta_floor_deg(t_now, x_pos, h, cfg)
profile_floor_deg = openloop_theta_profile(t_now, cfg) - cfg.jump.theta_margin_deg;
blend = jump_height_lead_blend(x_pos, h, cfg);
capture_floor_deg = cfg.capture.theta_max_deg;
theta_deg = (1 - blend) * profile_floor_deg + blend * capture_floor_deg;
end

function theta_deg = jump_theta_cap_deg(t_now, x_pos, h, cfg)
profile_cap_deg = openloop_theta_profile(t_now, cfg);
blend = jump_height_lead_blend(x_pos, h, cfg);
capture_cap_deg = max(cfg.capture.theta_max_deg, capture_theta_command_deg([x_pos; 0; -h], cfg));
theta_deg = (1 - blend) * profile_cap_deg + blend * capture_cap_deg;
end

function blend = jump_height_lead_blend(x_pos, h, cfg)
[ahead_by_m, high_ratio, margin_m] = jump_height_lead(x_pos, h, cfg);
lead_margin = max(margin_m, eps);
ratio_margin = max(1 - cfg.jump.early_exit_height_ratio, eps);
lead_blend = min(max(ahead_by_m / lead_margin, 0), 1);
ratio_blend = min(max((high_ratio - 0.75) / ratio_margin, 0), 1);
blend = max(lead_blend, ratio_blend);
end

function [ahead_by_m, high_ratio, margin_m] = jump_height_lead(x_pos, h, cfg)
x_f = max(cfg.plan.target.pf(1), eps);
h_f = max(-cfg.plan.target.pf(3), eps);
x_ratio = min(max(x_pos / x_f, 0), 1);
h_line = h_f * x_ratio;
margin_m = cfg.jump.early_exit_margin_ratio * h_f;
ahead_by_m = h - h_line;
high_ratio = h / h_f;
end

function theta_deg = capture_theta_command_deg(x, cfg)
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
x_rem = max(x_target - x(1), 0.5);
h_err = h_target - (-x(3));
path_gamma_deg = rad2deg(atan2(h_err, x_rem));
theta_deg = min(max(path_gamma_deg, cfg.capture.theta_min_deg), cfg.capture.theta_max_deg);
end

function hdot_cmd = capture_height_rate_command(x, cfg)
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
x_rem = max(x_target - x(1), 0.5);
h = -x(3);
h_err = h_target - h;
path_gamma = atan2(h_err, x_rem);
V_cmd = 0.5 * (cfg.capture.Va_min_mps + cfg.capture.Va_max_mps);
hdot_cmd = V_cmd * sin(path_gamma);
hdot_cmd = min(max(hdot_cmd, cfg.terminal_refine.hdot_min_mps), ...
    cfg.terminal_refine.hdot_max_mps);
end

function value = advance_toward(current, target, max_step)
delta = target - current;
step = min(abs(delta), max(max_step, 0));
value = current + sign(delta) * step;
end

function yes = is_terminal_refine_phase(x, t_now, cfg)
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
x_err = x_target - x(1);
h_err = h_target - (-x(3));
dist_to_target = hypot(x_err, h_err);
T_remain = cfg.plan.total_time_s - t_now;
yes = x(1) / max(x_target, eps) > cfg.terminal_refine.x_enter_ratio ...
    || T_remain < cfg.terminal_refine.T_remain_enter_s ...
    || dist_to_target < cfg.terminal_refine.dist_enter_x_ratio * x_target;
end

function ref = terminal_refine_ref(ref, x, Va_now, t_now, cfg, param)
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
Va_target = cfg.plan.target.V_f_mps;
h = -x(3);
x_err = x_target - x(1);
h_err = h_target - h;
Va_err = Va_target - Va_now;
raw_ref_x = ref.p_d(1);
raw_ref_h = ref.h_d;
if isfield(ref, 'path_speed_mps') && isfinite(ref.path_speed_mps)
    raw_path_speed = ref.path_speed_mps;
else
    raw_path_speed = hypot(ref.v_d(1), -ref.v_d(3));
end

tgo = max(cfg.plan.total_time_s - t_now, 0.5);
progress = mission_progress(x, t_now, cfg);
kx = cfg.terminal_refine.kx;
hdot_max_cfg = cfg.terminal_refine.hdot_max_mps;
Va_upper_delta = cfg.terminal_refine.Va_upper_delta_mps;
Va_lower_delta = cfg.terminal_refine.Va_lower_delta_mps;
x_error_Va_gain = cfg.terminal_refine.x_error_Va_gain;
kh = cfg.terminal_refine.kh;
throttle_base = cfg.terminal_refine.throttle_base;
Vx_max_bias = 0.0;
theta_max_deg = cfg.terminal_refine.theta_max_deg;
Vx_max_cfg = cfg.terminal_refine.Vx_max_mps;
adaptive_terminal = cfg.plan.theta_initial_deg >= cfg.terminal_refine.adaptive_enable_theta_deg;
height_lag_blend = 0.0;
if adaptive_terminal
    height_lag_blend = min(max((h_err - cfg.terminal_refine.height_lag_enter_m) / ...
        max(cfg.terminal_refine.height_lag_full_m - cfg.terminal_refine.height_lag_enter_m, eps), 0), 1);
end
if height_lag_blend > 0
    Va_lower_delta = (1 - height_lag_blend) * Va_lower_delta ...
        + height_lag_blend * cfg.terminal_refine.height_lag_Va_lower_delta_mps;
    x_error_Va_gain = (1 - height_lag_blend) * x_error_Va_gain ...
        + height_lag_blend * cfg.terminal_refine.height_lag_x_error_Va_gain;
    kh = (1 - height_lag_blend) * kh ...
        + height_lag_blend * cfg.terminal_refine.height_lag_kh;
    hdot_max_cfg = max(hdot_max_cfg, ...
        (1 - height_lag_blend) * hdot_max_cfg ...
        + height_lag_blend * cfg.terminal_refine.height_lag_hdot_max_mps);
    theta_max_deg = max(theta_max_deg, cfg.terminal_refine.height_lag_theta_max_deg);
    Vx_max_cfg = (1 - height_lag_blend) * Vx_max_cfg ...
        + height_lag_blend * cfg.terminal_refine.height_lag_Vx_max_mps;
    throttle_base = (1 - height_lag_blend) * throttle_base ...
        + height_lag_blend * cfg.terminal_refine.height_lag_throttle_base;
end
x_capture_blend = 0.0;
if adaptive_terminal
    x_capture_blend = min(max((cfg.terminal_refine.x_capture_enter_m - x_err) / ...
        max(cfg.terminal_refine.x_capture_enter_m, eps), 0), 1);
end
theta_bias_deg = 0.0;
if x_capture_blend > 0
    Va_lower_delta = (1 - x_capture_blend) * Va_lower_delta ...
        + x_capture_blend * cfg.terminal_refine.x_capture_Va_lower_delta_mps;
    x_error_Va_gain = (1 - x_capture_blend) * x_error_Va_gain ...
        + x_capture_blend * cfg.terminal_refine.x_capture_x_error_Va_gain;
    Vx_max_cfg = (1 - x_capture_blend) * Vx_max_cfg ...
        + x_capture_blend * cfg.terminal_refine.x_capture_Vx_max_mps;
    throttle_base = (1 - x_capture_blend) * throttle_base ...
        + x_capture_blend * cfg.terminal_refine.x_capture_throttle_base;
    theta_bias_deg = x_capture_blend * cfg.terminal_refine.x_capture_theta_bias_deg;
end
if cfg.scheduler.enabled
    if progress.lag && Va_now > 8.5
        kx = kx * cfg.scheduler.lag_kx_multiplier;
        hdot_max_cfg = hdot_max_cfg * cfg.scheduler.lag_hdot_max_scale;
        Vx_max_bias = cfg.scheduler.lag_Vx_boost_mps;
    end
    if progress.ahead
        Va_upper_delta = min(Va_upper_delta, cfg.scheduler.ahead_Va_upper_delta_mps);
    end
    if progress.height_lead
        hdot_max_cfg = hdot_max_cfg * cfg.scheduler.height_lead_hdot_max_scale;
        theta_max_deg = min(theta_max_deg, cfg.scheduler.height_lead_theta_max_deg);
    end
end
Vx_cmd_min = max(0.75 * Va_target, cfg.terminal_refine.Vx_min_mps);
Vx_cmd_max = min(1.25 * Va_target + Vx_max_bias, Vx_max_cfg);
if cfg.scheduler.enabled && progress.ahead
    Vx_cmd_max = min(Vx_cmd_max, Va_target + cfg.scheduler.ahead_Vx_upper_delta_mps);
end
hdot_cmd_min = max(-0.4 * Va_target, cfg.terminal_refine.hdot_min_mps);
hdot_cmd_max = min(0.5 * Va_target, hdot_max_cfg);
Va_cmd_min = max(cfg.terminal_refine.Va_min_mps, Va_target - Va_lower_delta);
Va_cmd_max = min(cfg.terminal_refine.Va_max_mps, Va_target + Va_upper_delta);
Vx_cmd = min(max(Va_target + kx * x_err / tgo, Vx_cmd_min), Vx_cmd_max);
hdot_cmd = min(max(kh * h_err / tgo, hdot_cmd_min), hdot_cmd_max);
gamma_cmd = atan2(hdot_cmd, max(Vx_cmd, 3.0));
theta_deg = rad2deg(gamma_cmd) + cfg.terminal_refine.alpha_trim_deg;
theta_deg = theta_deg + theta_bias_deg;
theta_deg = min(max(theta_deg, cfg.terminal_refine.theta_min_deg), theta_max_deg);
terminal_speed = hypot(Vx_cmd, hdot_cmd);
blend = min(max(cfg.terminal_refine.path_speed_blend, 0), 1);
Va_base = blend * raw_path_speed + (1 - blend) * terminal_speed;
Va_x_error = (1 - x_capture_blend) * x_err ...
    + x_capture_blend * min(x_err, 0);
Va_cmd = Va_base ...
    + cfg.terminal_refine.kV * Va_err ...
    + x_error_Va_gain * (Va_x_error / tgo);
Va_cmd = min(max(Va_cmd, Va_cmd_min), Va_cmd_max);
Vx_cmd = min(Vx_cmd, sqrt(max(Va_cmd^2 - hdot_cmd^2, 0)));
gamma_cmd = atan2(hdot_cmd, max(Vx_cmd, 3.0));
theta_deg = rad2deg(gamma_cmd) + cfg.terminal_refine.alpha_trim_deg;
theta_deg = theta_deg + theta_bias_deg;
theta_deg = min(max(theta_deg, cfg.terminal_refine.theta_min_deg), theta_max_deg);

ref.theta_d = deg2rad(theta_deg);
ref.gamma_d = gamma_cmd;
ref.Va_d = Va_cmd;
ref.h_d = raw_ref_h;
if isfield(ref, 'p_d') && numel(ref.p_d) >= 3
    ref.p_d(1) = raw_ref_x;
    ref.p_d(3) = -raw_ref_h;
end
ref.path_speed_mps = raw_path_speed;
throttle_d = throttle_base ...
    + cfg.terminal_refine.throttle_Va_gain * (Va_cmd - Va_now) ...
    + 0.02 * Va_err;
throttle_d = min(max(throttle_d, ...
    cfg.terminal_refine.throttle_min_fraction * param.fw_throttle_max), ...
    cfg.terminal_refine.throttle_max_fraction * param.fw_throttle_max);
ref.throttle_d = throttle_d;
end

function [ref, flags] = apply_progress_scheduler_ref(ref, x, Va_now, t_now, mode, cfg)
flags = struct('lag', false, 'ahead', false, 'height_lead', false);
if ~cfg.scheduler.enabled || mode == "SAFETY_RECOVERY"
    return;
end
progress = mission_progress(x, t_now, cfg);
flags.lag = progress.lag && Va_now > 8.5;
flags.ahead = progress.ahead;
flags.height_lead = progress.height_lead;

theta_deg = rad2deg(ref.theta_d);
Va_target = cfg.plan.target.V_f_mps;
if flags.lag
    theta_deg = theta_deg - cfg.scheduler.lag_theta_delta_deg;
    if isfield(ref, 'v_d') && numel(ref.v_d) >= 1
        ref.v_d(1) = min(ref.v_d(1) + cfg.scheduler.lag_Vx_boost_mps, cfg.terminal_refine.Vx_max_mps);
    end
    if isfield(ref, 'Va_d')
        ref.Va_d = min(max(ref.Va_d, Va_target), min(cfg.terminal_refine.Va_max_mps, Va_target + cfg.terminal_refine.Va_upper_delta_mps));
    end
end
if flags.ahead
    if isfield(ref, 'Va_d')
        ref.Va_d = min(ref.Va_d, Va_target + cfg.scheduler.ahead_Va_upper_delta_mps);
    end
    if isfield(ref, 'v_d') && numel(ref.v_d) >= 1
        ref.v_d(1) = min(ref.v_d(1), Va_target + cfg.scheduler.ahead_Vx_upper_delta_mps);
    end
end
if flags.height_lead
    theta_deg = min(theta_deg, cfg.scheduler.height_lead_theta_max_deg);
    if isfield(ref, 'v_d') && numel(ref.v_d) >= 3
        ref.v_d(3) = max(ref.v_d(3), -cfg.terminal_refine.hdot_max_mps * cfg.scheduler.height_lead_hdot_max_scale);
    end
end
ref.theta_d = deg2rad(min(max(theta_deg, cfg.terminal_refine.theta_min_deg), cfg.terminal_refine.theta_max_deg));
end

function ref = smooth_command_ref(ref, last_ref, cfg, param)
if isempty(last_ref) || ~isfield(last_ref, 'h_d') || ~isfinite(last_ref.h_d)
    return;
end
dt = max(param.ctrl_dt, eps);
max_dh = max(cfg.command.ref_h_rate_limit_mps, 0) * dt;
old_h = last_ref.h_d;
new_h = advance_toward(old_h, ref.h_d, max_dh);
if abs(new_h - ref.h_d) <= 1e-9
    return;
end

ref.h_d = new_h;
ref.h_dot_d = (new_h - old_h) / dt;
if isfield(ref, 'p_d') && numel(ref.p_d) >= 3
    ref.p_d(3) = -new_h;
end
if isfield(ref, 'v_d') && numel(ref.v_d) >= 3
    ref.v_d(3) = -ref.h_dot_d;
end
if isfield(ref, 'path_speed_mps') && isfield(ref, 'v_d') && numel(ref.v_d) >= 3
    ref.path_speed_mps = hypot(ref.v_d(1), -ref.v_d(3));
end
end

function progress = mission_progress(x, t_now, cfg)
x_f = max(cfg.plan.target.pf(1), eps);
h_f = max(-cfg.plan.target.pf(3), eps);
tau = min(max(t_now / max(cfg.plan.total_time_s, eps), 0), 1.5);
sx = x(1) / x_f;
sh = -x(3) / h_f;
progress = struct();
progress.tau = tau;
progress.sx = sx;
progress.sh = sh;
progress.lag = sx < tau - cfg.scheduler.progress_lag_margin;
progress.ahead = sx > tau + cfg.scheduler.progress_ahead_margin;
progress.height_lead = sh > sx + cfg.scheduler.height_lead_margin;
end

function theta_deg = openloop_theta_profile(t_now, cfg)
tau = min(max(t_now / max(cfg.plan.total_time_s, eps), 0), 1);
theta0 = cfg.plan.theta_initial_deg;
theta_peak = cfg.jump.theta_peak_deg;
theta_final = cfg.jump.theta_final_deg;
peak_tau = cfg.jump.theta_peak_time_ratio;
hold_tau = cfg.jump.theta_hold_until_ratio;
rise = smoothstep(tau / max(peak_tau, eps));
rise_shape = theta0 + (theta_peak - theta0) * rise;
drop_progress = smoothstep((tau - hold_tau) / max(1 - hold_tau, eps));
drop_shape = theta_peak + (theta_final - theta_peak) * drop_progress;
theta_deg = rise_shape;
if tau >= peak_tau
    theta_deg = theta_peak;
end
if tau >= hold_tau
    theta_deg = drop_shape;
end
end

function err_deg = theta_ref_error_for_mode(theta, theta_ref, k)
if k > 1 && isfinite(theta_ref(k - 1))
    err_deg = rad2deg(theta(k) - theta_ref(k - 1));
else
    err_deg = 0;
end
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 .* x);
end

function validator = validate_shaped_traj(traj, cfg, param)
t = linspace(0, traj.durations, cfg.validator.n_eval);
sample = gj_eval_traj(traj, t);
x = sample.p(1, :);
h = -sample.p(3, :);
vx = sample.v(1, :);
h_dot = -sample.v(3, :);
Va = hypot(vx, h_dot);
gamma_deg = rad2deg(atan2(h_dot, max(vx, 1e-9)));
ax = sample.a(1, :);
h_ddot = -sample.a(3, :);
jx = sample.j(1, :);
h_jerk = -sample.j(3, :);
tau = t / max(traj.durations, eps);
h_upper = height_upper_bound(-traj.waypoints(1, 3), -traj.waypoints(end, 3), cfg, tau);
force_x = max(ax, 0.2);
force_h = h_ddot + param.g;
force_norm = hypot(force_x, force_h);
throttle_est = min(max(force_norm / max(22.0, eps), 0), 1.5);
theta_proxy = atan2(force_h, force_x);
theta_accel = gradient(gradient(theta_proxy, t), t);
pitch_moment_fraction = abs(param.J(2, 2) .* theta_accel) ./ max(param.moment_max(2), eps);

late_idx = tau >= cfg.validator.late_ratio;
h75 = interp1(tau, h, 0.75, 'linear') / max(-traj.waypoints(end, 3), eps);
h80 = interp1(tau, h, 0.80, 'linear') / max(-traj.waypoints(end, 3), eps);
validator = struct();
validator.min_late_Va = min(Va(late_idx));
validator.height_at_75 = h75;
validator.height_at_80 = h80;
validator.max_gamma_deg = max(gamma_deg);
validator.x_monotonic = min(diff(x)) >= cfg.validator.min_dx_m;
validator.h_monotonic = min(diff(h)) >= cfg.validator.min_dh_m;
validator.h_upper_violation = max(max(h - h_upper, 0));
validator.max_throttle_est = max(throttle_est);
validator.max_pitch_moment_fraction = max(pitch_moment_fraction);
validator.fail_Va = validator.min_late_Va < cfg.validator.min_late_Va_mps;
validator.fail_h_upper = validator.h_upper_violation > cfg.validator.h_upper_violation_max_m;
validator.fail_height_progress = validator.height_at_75 >= cfg.validator.height_75_max ...
    || validator.height_at_80 >= cfg.validator.height_80_max;
validator.fail_gamma = validator.max_gamma_deg >= cfg.validator.max_gamma_deg;
validator.fail_throttle = validator.max_throttle_est > cfg.validator.max_throttle;
validator.fail_moment = validator.max_pitch_moment_fraction > cfg.validator.max_pitch_moment_fraction;
validator.fail_monotonic = ~validator.x_monotonic || ~validator.h_monotonic;
validator.safety_failed = validator.fail_Va ...
    || validator.fail_gamma ...
    || validator.fail_throttle ...
    || validator.fail_monotonic;
validator.similarity_failed = validator.fail_h_upper ...
    || validator.fail_height_progress ...
    || validator.fail_moment;
validator.validator_failed = validator.safety_failed || validator.similarity_failed;
end

function h_upper = height_upper_bound(h0, hf, cfg, tau)
terminal_upper = hf + cfg.h_upper_margin;
tau_gate = min(max(cfg.h_upper_progress_tau, 1e-3), 0.999);
ratio_gate = min(max(cfg.h_upper_progress_ratio, 0.05), 1.0);
power = max(cfg.h_upper_progress_power, 0.05);
ratio = zeros(size(tau));
before = tau <= tau_gate;
ratio(before) = ratio_gate .* (tau(before) ./ tau_gate).^power;
s = (tau(~before) - tau_gate) ./ (1 - tau_gate);
ratio(~before) = ratio_gate + (1 - ratio_gate) .* s;
h_upper = min(terminal_upper, h0 + max(hf - h0, 0) .* ratio);
end

function ref = make_command_ref(sample, cfg, param, theta_now_deg)
p = sample.p(:, 1);
v = sample.v(:, 1);
a = sample.a(:, 1);
vx = v(1);
h_dot = -v(3);
ax = a(1);
h_ddot = -a(3);
path_speed = hypot(vx, h_dot);
gamma = atan2(h_dot, max(vx, 1e-9));
gamma_dot = (vx * h_ddot - h_dot * ax) / max(path_speed^2, 0.5^2);

Va_for_aero = max(path_speed, cfg.command_speed_floor_mps);
lift_specific = max(Va_for_aero * gamma_dot + param.g * cos(gamma), 0);
qbar = 0.5 * param.rho * Va_for_aero^2;
CL_req = param.m * lift_specific / max(qbar * param.S, eps);
alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, theta_now_deg);
theta_deg = rad2deg(gamma) + alpha_deg;
theta_deg = min(max(theta_deg, cfg.theta_min_deg), cfg.theta_max_deg);
alpha_deg = theta_deg - rad2deg(gamma);

ref = struct();
ref.p_d = p;
ref.v_d = v;
ref.a_d = a;
ref.h_d = -p(3);
ref.h_dot_d = -v(3);
ref.chi_d = 0;
ref.gamma_d = gamma;
ref.alpha_d = deg2rad(alpha_deg);
ref.theta_d = deg2rad(theta_deg);
ref.Va_d = max(path_speed, cfg.command_speed_floor_mps);
ref.path_speed_mps = path_speed;
end

function alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, alpha_initial_deg)
persistent cache_alpha_min cache_alpha_max cache_use_full cache_alpha_grid_deg cache_CL_grid
use_full = isfield(param, 'aero_fullalpha_arr') && isfield(param.aero, 'CL_full_arr');
cache_valid = ~isempty(cache_CL_grid) ...
    && cache_alpha_min == cfg.alpha_min_deg ...
    && cache_alpha_max == cfg.alpha_max_deg ...
    && cache_use_full == use_full;
if ~cache_valid
    cache_alpha_min = cfg.alpha_min_deg;
    cache_alpha_max = cfg.alpha_max_deg;
    cache_use_full = use_full;
    cache_alpha_grid_deg = linspace(cfg.alpha_min_deg, cfg.alpha_max_deg, 721);
    alpha_grid_rad = deg2rad(cache_alpha_grid_deg);
    if use_full
        cache_CL_grid = interp1(param.aero_fullalpha_arr, param.aero.CL_full_arr, ...
            alpha_grid_rad, 'linear', 'extrap');
    else
        cache_CL_grid = interp1(param.bigalpha_arr, param.aero.CL_arr, ...
            alpha_grid_rad, 'linear', 'extrap');
    end
end
continuity_penalty = 0.002 * abs(cache_alpha_grid_deg - alpha_initial_deg);
[~, idx] = min(abs(cache_CL_grid - CL_req) + continuity_penalty);
alpha_deg = cache_alpha_grid_deg(idx);
end

function warmup_shaped_planner(tspan, X, theta0, cfg, param)
warm_times = [0, 0.05, 0.10, 0.20, 0.40, 0.80, 2.0, 4.0];
for i = 1:numel(warm_times)
    warm_tspan = tspan;
    warm_tspan(1) = warm_times(i);
    state_now = state_from_sim(warm_tspan, X, 1, theta0, cfg, param);
    state_now.t = warm_times(i);
    replan_shaped_once(state_now, cfg.plan.target, cfg.plan, param);
end
end

function state_now = state_from_sim(tspan, X, k, theta, cfg, param)
if k > 1
    dt = max(tspan(k) - tspan(k - 1), eps);
    a_ned = (X(4:6, k) - X(4:6, k - 1)) / dt;
else
    theta0 = deg2rad(cfg.plan.theta_initial_deg);
    initial_thrust_accel = cfg.release.thrust_accel_mps2;
    if isfield(cfg.release, 'initial_thrust_accel_mps2') && cfg.release.initial_thrust_accel_mps2 > 0
        initial_thrust_accel = cfg.release.initial_thrust_accel_mps2;
    end
    ax0 = initial_thrust_accel * cos(theta0);
    ah0 = initial_thrust_accel * sin(theta0) - param.g;
    a_ned = [ax0; 0; -ah0];
end
state_now = struct();
state_now.t = tspan(k);
state_now.p_ned = X(1:3, k);
state_now.v_ned = X(4:6, k);
state_now.a_ned = a_ned;
state_now.j_ned = [0; 0; 0];
state_now.theta_deg = rad2deg(theta);
end

function ref = controller_ref(plan_ref, x, t, Va_now, cfg, param)
ref = plan_ref;
x_err = ref.p_d(1) - x(1);
vx_err = ref.v_d(1) - x(4);
ref.Va_d = max(ref.Va_d + cfg.adapter.x_gain * x_err ...
    + cfg.adapter.vx_gain * vx_err, cfg.adapter.Va_command_floor_mps);
h = -x(3);
h_dot = -x(6);
h_err = ref.h_d - h;
h_dot_err = ref.h_dot_d - h_dot;
speed_err = ref.Va_d - Va_now;
ax_ref = ref.a_d(1);
ah_ref = -ref.a_d(3);
initial_boost = cfg.adapter.boost_amp * exp(-t / max(cfg.adapter.boost_tau_s, eps));
throttle_d = cfg.adapter.throttle_base ...
    + cfg.adapter.h_gain * h_err ...
    + cfg.adapter.h_dot_gain * h_dot_err ...
    + cfg.adapter.Va_gain * speed_err ...
    + cfg.adapter.x_throttle_gain * x_err ...
    + cfg.adapter.vx_throttle_gain * vx_err ...
    + cfg.adapter.ax_ff_gain * max(0, ax_ref) ...
    + cfg.adapter.ah_ff_gain * max(0, ah_ref) ...
    + initial_boost;
ref.throttle_d = min(max(throttle_d, param.fw_throttle_min), cfg.command.max_main_throttle);
end

function plot_realtime_tracking(sim, metrics, fig_dir)
fig = figure('Color', 'w', 'Position', [80, 80, 1280, 760]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(sim.X(1, :), sim.h_m, 'r-', 'LineWidth', 1.8); hold on;
plot(sim.x_target_m, sim.h_target_m, 'ko', 'MarkerFaceColor', 'k'); grid on;
xlabel('x / m'); ylabel('h / m'); title('realtime path');
legend('actual', 'target', 'Location', 'best');

nexttile;
plot(sim.t, sim.h_m, 'r-', 'LineWidth', 1.5); hold on;
yline(sim.h_target_m, 'k--'); grid on;
xlabel('t / s'); ylabel('h / m'); title('altitude');

nexttile;
plot(sim.t, sim.X(1, :), 'r-', 'LineWidth', 1.5); hold on;
yline(sim.x_target_m, 'k--'); grid on;
xlabel('t / s'); ylabel('x / m'); title('forward distance');

nexttile;
plot(sim.t, sim.Va_ref_mps, 'b--', sim.t, sim.Va_mps, 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('V_a / m/s'); title('airspeed');
legend('cmd', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, sim.theta_ref_deg, 'b--', sim.t, sim.theta_deg, 'r-', ...
    sim.t, sim.theta_profile_ref_deg, 'k:', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('\theta / deg'); title('pitch command');
legend('cmd', 'actual', 'open-loop profile', 'Location', 'best');

nexttile;
plot(sim.t, sim.plan_accept, 'g.', 'MarkerSize', 9); hold on;
plot(sim.t, sim.plan_reject, 'r.', 'MarkerSize', 9);
plot(sim.t, sim.mode_id == 2, 'm.', 'MarkerSize', 8);
plot(sim.t, sim.mode_id == 3, 'c.', 'MarkerSize', 8);
plot(sim.t, sim.mode_id == 4, 'b.', 'MarkerSize', 8);
plot(sim.t, sim.mode_id == 5, 'k.', 'MarkerSize', 8); grid on;
xlabel('t / s'); ylabel('state'); title('gating / recovery');
ylim([-0.1, 1.1]);
legend('accept', 'reject', 'safety recovery', 'task recovery', 'capture', 'terminal refine', 'Location', 'best');

sgtitle(sprintf('Shaped 20Hz replanning: h err %.2f m, x err %.2f m, success %d', ...
    metrics.final_altitude_error_m, metrics.final_x_error_m, metrics.tracking_success));
exportgraphics(fig, fullfile(fig_dir, 'realtime_replan_shaped_tracking.png'), 'Resolution', 180);
end

function plot_realtime_actuators(sim, metrics, fig_dir)
fig = figure('Color', 'w', 'Position', [80, 80, 1280, 700]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(sim.t, sim.main_u', 'LineWidth', 1.0); grid on;
xlabel('t / s'); ylabel('main throttle'); title('main throttles');
ylim([0, 1.05]);

nexttile;
plot(sim.t, sim.pitch_moment_fraction, 'm-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('|M_y| / M_{y,max}'); title('pitch moment fraction');
ylim([0, 1.05]);

nexttile;
plot(sim.t, sim.elevon_deg(1, :), 'b-', sim.t, sim.elevon_deg(2, :), 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('elevon / deg'); title('elevons');
legend('left', 'right', 'Location', 'best');

nexttile;
plot(sim.t, sim.planner_time_s, 'k.', 'MarkerSize', 9); hold on;
plot(sim.t, sim.planner_solve_time_s, 'r.', 'MarkerSize', 8); grid on;
xlabel('t / s'); ylabel('time / s'); title('planner timing');
legend('total', 'solve', 'Location', 'best');

sgtitle(sprintf('Actuators: max throttle %.2f, max pitch moment frac %.2f', ...
    metrics.max_throttle, metrics.max_pitch_moment_fraction));
exportgraphics(fig, fullfile(fig_dir, 'realtime_replan_shaped_actuators.png'), 'Resolution', 180);
end

function plot_realtime_initial_mixing(sim, metrics, fig_dir)
idx = sim.t <= 1.0 + 1e-9;
t = sim.t(idx);

fig = figure('Color', 'w', 'Position', [60, 60, 1380, 880]);
tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(t, sim.theta_error_deg(idx), 'r-', ...
    t, sim.roll_error_deg(idx), 'b-', ...
    t, sim.yaw_error_deg(idx), 'k-', 'LineWidth', 1.4); grid on;
xlabel('t / s'); ylabel('error / deg'); title('attitude errors, first 1 s');
legend('\theta', 'roll', 'yaw', 'Location', 'best');

nexttile;
plot(t, sim.m_des_Nm(:, idx)', 'LineWidth', 1.4); grid on;
xlabel('t / s'); ylabel('moment / N m'); title('moment commands');
legend('M_x roll', 'M_y pitch', 'M_z yaw', 'Location', 'best');

nexttile;
plot(t, sim.elevon_deg(1, idx), 'b-', t, sim.elevon_deg(2, idx), 'r-', 'LineWidth', 1.4); grid on;
xlabel('t / s'); ylabel('elevon / deg'); title('actual elevons');
legend('left', 'right', 'Location', 'best');

nexttile;
plot(t, sim.elevon_roll_contrib_deg(1, idx), 'b-', ...
    t, sim.elevon_roll_contrib_deg(2, idx), 'r-', ...
    t, sim.elevon_pitch_contrib_deg(1, idx), 'b--', ...
    t, sim.elevon_pitch_contrib_deg(2, idx), 'r--', ...
    t, sim.elevon_yaw_contrib_deg(1, idx), 'b:', ...
    t, sim.elevon_yaw_contrib_deg(2, idx), 'r:', 'LineWidth', 1.2); grid on;
xlabel('t / s'); ylabel('diagnostic elevon / deg'); title('axis-wise elevon mix');
legend('roll L', 'roll R', 'pitch L', 'pitch R', 'yaw L', 'yaw R', 'Location', 'best');

nexttile([1, 2]);
plot(t, sim.main_u(:, idx)', 'LineWidth', 1.0); grid on;
xlabel('t / s'); ylabel('throttle'); title('main motor throttles, first 1 s');
ylim([0, 1.05]);

sgtitle(sprintf('Initial allocation diagnostics: h@x40 %.2f m, success %d', ...
    metrics.h_at_x40_m, metrics.tracking_success));
exportgraphics(fig, fullfile(fig_dir, 'realtime_replan_initial_mixing.png'), 'Resolution', 180);

mix_table = table(t(:), ...
    sim.elevon_deg(1, idx)', sim.elevon_deg(2, idx)', ...
    sim.elevon_roll_contrib_deg(1, idx)', sim.elevon_roll_contrib_deg(2, idx)', ...
    sim.elevon_pitch_contrib_deg(1, idx)', sim.elevon_pitch_contrib_deg(2, idx)', ...
    sim.elevon_yaw_contrib_deg(1, idx)', sim.elevon_yaw_contrib_deg(2, idx)', ...
    sim.theta_error_deg(idx)', sim.roll_error_deg(idx)', sim.yaw_error_deg(idx)', ...
    sim.m_des_Nm(1, idx)', sim.m_des_Nm(2, idx)', sim.m_des_Nm(3, idx)', ...
    'VariableNames', {'t_s', ...
    'elevon_left_deg', 'elevon_right_deg', ...
    'roll_left_deg', 'roll_right_deg', ...
    'pitch_left_deg', 'pitch_right_deg', ...
    'yaw_left_deg', 'yaw_right_deg', ...
    'theta_error_deg', 'roll_error_deg', 'yaw_error_deg', ...
    'Mx_cmd_Nm', 'My_cmd_Nm', 'Mz_cmd_Nm'});
writetable(mix_table, fullfile(fileparts(fig_dir), 'initial_1s_elevon_mixing.csv'));
end

function mix_dbg = elevon_mixing_diagnostic(dbg, param)
mix_dbg = struct();
mix_dbg.roll_deg = [NaN; NaN];
mix_dbg.pitch_deg = [NaN; NaN];
mix_dbg.yaw_deg = [0; 0];
if ~isfield(dbg, 'alloc') || ~isfield(dbg.alloc, 'B') || ~isfield(dbg, 'm_des')
    return;
end

B = dbg.alloc.B;
if size(B, 1) < 2 || size(B, 2) < 2
    return;
end
Be = B(1:2, 1:2);
lambda = 1e-5;
if isfield(param, 'fw_alloc_lambda')
    lambda = param.fw_alloc_lambda;
end
solve_axis = @(target_mxy) (Be' * Be + lambda * eye(2)) \ (Be' * target_mxy(:));
mix_dbg.roll_deg = rad2deg(sat(solve_axis([dbg.m_des(1); 0]), ...
    param.delta_ae_lim(1), param.delta_ae_lim(2)));
mix_dbg.pitch_deg = rad2deg(sat(solve_axis([0; dbg.m_des(2)]), ...
    param.delta_ae_lim(1), param.delta_ae_lim(2)));
% This fixed-wing allocator intentionally does not allocate direct yaw
% moment to elevons; yaw is converted to roll by the outer course loop.
mix_dbg.yaw_deg = [0; 0];
end

function [theta, alpha, gamma, Va, roll, yaw] = flight_metrics(x, param)
q_eb = x(7:10) / norm(x(7:10));
eul = quat2eul(q_eb', 'ZYX');
yaw = eul(1);
theta = eul(2);
roll = eul(3);
R_eb = quat2rotm(q_eb');
R_be = R_eb';
Va_b = R_be * (x(4:6) - param.wind(:));
Va = norm(Va_b);
alpha = atan2(Va_b(3), Va_b(1));
vh = hypot(x(4), x(5));
gamma = atan2(-x(6), max(vh, 1e-9));
end

function a = wrap_to_pi_local(a)
a = mod(a + pi, 2*pi) - pi;
end

function t_liftoff = first_liftoff_time(tspan, h)
idx = find(h > 0.2, 1, 'first');
if isempty(idx)
    t_liftoff = NaN;
else
    t_liftoff = tspan(idx);
end
end

function v = rowvec(v)
v = double(v(:))';
end
