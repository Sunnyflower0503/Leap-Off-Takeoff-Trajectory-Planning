%% run_initial_support_angle_envelope.m
% Sweep the initial ground support pitch angle and evaluate three layers:
% constrained QP feasibility, shaped endpoint-fast KKT agreement, and
% closed-loop trackability.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

out_dir = fullfile(gj_dir, 'results', 'initial_support_angle_envelope_relaxed_v4');
fig_dir = fullfile(out_dir, 'figures');
closedloop_root = fullfile(out_dir, 'closedloop_cases');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
if ~exist(closedloop_root, 'dir'), mkdir(closedloop_root); end

cfg = envelope_config();
param = init_param_zx_fw_ctrl();
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.fw_gamma_max = 70 * param.D2R;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.38;
param.moment_max = [2.4; 3.4; 0.0];

fprintf('===== Initial support angle envelope sweep =====\n');
fprintf('Angles: %s deg\n', mat2str(cfg.theta_initial_set_deg));
fprintf('Realtime KKT preview agreement thresholds: RMSE x <= %.2f m, h <= %.2f m\n', ...
    cfg.kkt_rmse_x_pass_m, cfg.kkt_rmse_h_pass_m);

rows = repmat(empty_row(), numel(cfg.theta_initial_set_deg), 1);
artifacts = cell(numel(cfg.theta_initial_set_deg), 1);

for i = 1:numel(cfg.theta_initial_set_deg)
    theta0 = cfg.theta_initial_set_deg(i);
    c = nominal_case(theta0);
    fprintf('\n[%d/%d] theta0 = %.1f deg\n', i, numel(cfg.theta_initial_set_deg), theta0);

    try
        [row, artifact] = evaluate_planning_layers(c, cfg, param);
    catch ME
        row = empty_row();
        row.theta_initial_deg = theta0;
        row.fail_reason = string(ME.identifier);
        artifact = struct('error', ME);
        fprintf('  planning failed: %s\n', ME.message);
    end

    if cfg.run_closedloop
        [row, artifact] = evaluate_closedloop_layer(row, artifact, c, cfg, closedloop_root, this_dir);
    end

    rows(i) = row;
    artifacts{i} = artifact;
    fprintf('  qp=%d kkt=%d closedloop=%d, rmse_h=%.3f, final_h_err=%.3f, fail=%s\n', ...
        row.qp_soft_semantic_pass, row.realtime_kkt_agreement_pass, row.closedloop_success, ...
        row.realtime_kkt_rmse_h_m, row.closedloop_final_altitude_error_m, row.fail_reason);
end

summary = struct2table(rows);
writetable(summary, fullfile(out_dir, 'initial_support_angle_envelope_summary.csv'));
save(fullfile(out_dir, 'initial_support_angle_envelope_log.mat'), ...
    'summary', 'artifacts', 'cfg', 'param');

plot_envelope(summary, cfg, fig_dir);
write_report(summary, cfg, out_dir);

disp(' ');
disp(summary(:, {'theta_initial_deg', 'qp_feasible', 'qp_semantic_pass', ...
    'qp_soft_semantic_pass', 'kkt_semantic_pass', 'realtime_kkt_agreement_pass', ...
    'closedloop_success', 'realtime_kkt_rmse_x_m', 'realtime_kkt_rmse_h_m', ...
    'realtime_kkt_rmse_path_m', 'realtime_kkt_fit_score', ...
    'closedloop_final_x_error_m', ...
    'closedloop_final_altitude_error_m', 'closedloop_final_Va_mps', 'fail_reason'}));
fprintf('Saved: %s\n', fullfile(out_dir, 'initial_support_angle_envelope_summary.csv'));
fprintf('Saved report: %s\n', fullfile(out_dir, 'initial_support_angle_envelope_report.md'));
fprintf('===== Initial support angle envelope sweep complete =====\n');

function cfg = envelope_config()
cfg = struct();
cfg.theta_initial_set_deg = 30:5:60;
cfg.run_closedloop = true;
cfg.reuse_closedloop_logs = false;

cfg.poly_order = 9;
cfg.n_eval = 260;
cfg.n_check = 120;
cfg.coeff_regularization = 1e-7;
cfg.release.thrust_accel_mps2 = 22.0;

cfg.shaped.h_tau = [0.78, 0.84];
cfg.shaped.h_ratio = [0.76, 0.82];
cfg.shaped.h_weight = [4.0e7, 4.0e7];
cfg.shaped.vx_enable = true;
cfg.shaped.vx_tau = 0.60;
cfg.shaped.vx_target_mps = 8.6;
cfg.shaped.vx_weight = 6.0e7;

cfg.h_upper_margin = 0.25;
cfg.h_upper_progress_enable = true;
cfg.h_upper_progress_tau = 0.88;
cfg.h_upper_progress_ratio = 0.95;
cfg.h_upper_progress_power = 0.55;
cfg.x_monotonic = true;
cfg.h_monotonic = true;
cfg.ax_min_initial = 0;
cfg.ax_min_frac = 0.12;
cfg.slack_weight = 1e5;
cfg.qp_slack_pass_tol = 1e-3;

cfg.Va_aero_floor_mps = 8.0;
cfg.late_Va_start_ratio = 0.6;
cfg.theta_min_deg = -10;
cfg.theta_max_deg = 65;
cfg.theta_smooth_window = 41;
cfg.theta_profile.enable = true;
cfg.theta_profile.peak_time_ratio = 0.30;
cfg.theta_profile.hold_until_ratio = 0.40;
cfg.theta_profile.final_deg = 8;
cfg.theta_profile.path_correction_weight = 0.18;
cfg.theta_profile.path_correction_limit_deg = 5.0;
cfg.final_theta_min_deg = -4;
cfg.final_theta_max_deg = 15;
cfg.alpha_min_deg = -6;
cfg.alpha_max_deg = 85;

cfg.pass.min_late_Va = 8.0;
cfg.pass.height_75_max = 0.92;
cfg.pass.height_80_max = 0.95;
cfg.pass.max_gamma = 40;
cfg.pass.max_throttle = 0.95;
cfg.pass.max_pitch_moment = 0.8;
cfg.pass.h_upper_violation = 0.25;
cfg.min_dx_m = -1e-7;
cfg.min_dh_m = -1e-7;

cfg.kkt_rmse_x_pass_m = 1.0;
cfg.kkt_rmse_h_pass_m = 1.0;
cfg.kkt_max_abs_h_pass_m = 1.8;
cfg.kkt_fit_score_zero_rmse_m = 2.0;
end

function c = nominal_case(theta0)
c = struct();
c.theta_initial_deg = theta0;
c.x_f_m = 40;
c.h_f_m = 10;
c.V_f_mps = 9;
c.a_x_f_mps2 = 1;
c.a_h_f_mps2 = 0;
c.t_total_s = 5.5;
c.h_shape_p = 1.15;
c.gamma_max_deg = 65;
c.theta_peak_deg = 50;
c.release_thrust_accel_mps2 = 20;
end

function row = empty_row()
row = struct();
row.theta_initial_deg = NaN;
row.release_ax0_mps2 = NaN;
row.release_ah0_mps2 = NaN;
row.qp_feasible = false;
row.qp_semantic_pass = false;
row.qp_solved = false;
row.qp_soft_semantic_pass = false;
row.qp_exitflag = NaN;
row.qp_max_slack = NaN;
row.qp_max_gamma_deg = NaN;
row.qp_max_throttle = NaN;
row.qp_max_pitch_moment = NaN;
row.qp_min_late_Va_mps = NaN;
row.qp_min_alpha_deg = NaN;
row.qp_max_alpha_deg = NaN;
row.kkt_semantic_pass = false;
row.kkt_agreement_pass = false;
row.kkt_rmse_x_m = NaN;
row.kkt_rmse_h_m = NaN;
row.kkt_rmse_Va_mps = NaN;
row.kkt_max_abs_x_m = NaN;
row.kkt_max_abs_h_m = NaN;
row.realtime_kkt_agreement_pass = false;
row.realtime_kkt_rmse_x_m = NaN;
row.realtime_kkt_rmse_h_m = NaN;
row.realtime_kkt_rmse_Va_mps = NaN;
row.realtime_kkt_max_abs_x_m = NaN;
row.realtime_kkt_max_abs_h_m = NaN;
row.realtime_kkt_rmse_path_m = NaN;
row.realtime_kkt_max_abs_path_m = NaN;
row.realtime_kkt_endpoint_x_error_m = NaN;
row.realtime_kkt_endpoint_h_error_m = NaN;
row.realtime_kkt_norm_rmse_path_pct = NaN;
row.realtime_kkt_fit_score = NaN;
row.closedloop_success = false;
row.closedloop_final_x_error_m = NaN;
row.closedloop_final_altitude_error_m = NaN;
row.closedloop_final_Va_mps = NaN;
row.closedloop_max_throttle = NaN;
row.closedloop_max_pitch_moment_fraction = NaN;
row.closedloop_max_abs_elevon_deg = NaN;
row.closedloop_accept_count = NaN;
row.closedloop_reject_count = NaN;
row.closedloop_validator_fail_count = NaN;
row.fail_reason = "";
end

function [row, artifact] = evaluate_planning_layers(c, cfg, param)
row = empty_row();
row.theta_initial_deg = c.theta_initial_deg;
release = release_accel_boundary(c, cfg, param);
row.release_ax0_mps2 = release.a_start_ned(1);
row.release_ah0_mps2 = -release.a_start_ned(3);

[traj_qp, exitflag_qp, info_qp] = solve_constrained(c, cfg, param);
row.qp_exitflag = exitflag_qp;
row.qp_max_slack = get_info_scalar(info_qp, 'max_slack');
row.qp_solved = exitflag_qp > 0;
row.qp_feasible = exitflag_qp > 0 && row.qp_max_slack <= cfg.qp_slack_pass_tol;

t = linspace(0, c.t_total_s, cfg.n_eval);
sample_qp = gj_eval_traj(traj_qp, t);
ref_qp = derive_reference(c, sample_qp, cfg, param);
metric_qp = evaluate_traj(c, sample_qp, ref_qp, cfg, traj_qp, exitflag_qp, info_qp);
row.qp_semantic_pass = row.qp_feasible && semantic_pass(metric_qp, cfg);
row.qp_soft_semantic_pass = row.qp_solved && semantic_pass(metric_qp, cfg);
row.qp_max_gamma_deg = metric_qp.max_gamma;
row.qp_max_throttle = metric_qp.max_throttle;
row.qp_max_pitch_moment = metric_qp.max_pitch_moment;
row.qp_min_late_Va_mps = metric_qp.min_late_Va;
row.qp_min_alpha_deg = min(ref_qp.alpha_ref_deg);
row.qp_max_alpha_deg = max(ref_qp.alpha_ref_deg);

traj_kkt = solve_endpoint_fast_shaped(c, cfg, param);
sample_kkt = gj_eval_traj(traj_kkt, t);
ref_kkt = derive_reference(c, sample_kkt, cfg, param);
metric_kkt = evaluate_traj(c, sample_kkt, ref_kkt, cfg, traj_kkt, 1, struct());
row.kkt_semantic_pass = semantic_pass(metric_kkt, cfg);

dx = sample_kkt.p(1, :) - sample_qp.p(1, :);
dh = -sample_kkt.p(3, :) - (-sample_qp.p(3, :));
dVa = ref_kkt.Va_ref_mps - ref_qp.Va_ref_mps;
row.kkt_rmse_x_m = sqrt(mean(dx.^2));
row.kkt_rmse_h_m = sqrt(mean(dh.^2));
row.kkt_rmse_Va_mps = sqrt(mean(dVa.^2));
row.kkt_max_abs_x_m = max(abs(dx));
row.kkt_max_abs_h_m = max(abs(dh));
row.kkt_agreement_pass = row.kkt_semantic_pass ...
    && row.kkt_rmse_x_m <= cfg.kkt_rmse_x_pass_m ...
    && row.kkt_rmse_h_m <= cfg.kkt_rmse_h_pass_m ...
    && row.kkt_max_abs_h_m <= cfg.kkt_max_abs_h_pass_m;

fail = strings(0, 1);
if ~row.qp_solved
    fail(end + 1) = "qp_unsolved"; %#ok<AGROW>
elseif ~row.qp_feasible
    fail(end + 1) = "qp_soft_slack_used"; %#ok<AGROW>
end
if row.qp_solved && ~row.qp_soft_semantic_pass, fail(end + 1) = "qp_semantic_fail"; end %#ok<AGROW>
row.fail_reason = strjoin(fail, ";");

artifact = struct();
artifact.c = c;
artifact.traj_qp = traj_qp;
artifact.traj_kkt = traj_kkt;
artifact.sample_qp = sample_qp;
artifact.sample_kkt = sample_kkt;
artifact.ref_qp = ref_qp;
artifact.ref_kkt = ref_kkt;
artifact.metric_qp = metric_qp;
artifact.metric_kkt = metric_kkt;
end

function [row, artifact] = evaluate_closedloop_layer(row, artifact, c, cfg, closedloop_root, this_dir)
envelope_cfg = cfg;
case_dir = fullfile(closedloop_root, sprintf('theta_%02.0fdeg', c.theta_initial_deg));
if ~exist(case_dir, 'dir'), mkdir(case_dir); end
try
    log_file = fullfile(case_dir, 'realtime_replan_shaped_log.mat');
    if envelope_cfg.reuse_closedloop_logs && exist(log_file, 'file')
        saved = load(log_file, 'sim', 'metrics');
        metrics = saved.metrics;
        sim = saved.sim;
    else
        GJ_REALTIME_SWEEP_MODE = true; %#ok<NASGU>
        GJ_REALTIME_OUT_DIR = case_dir; %#ok<NASGU>
        GJ_REALTIME_TARGET_OVERRIDE = struct( ...
            'xf', c.x_f_m, 'hf', c.h_f_m, 'Vf', c.V_f_mps, ...
            'axf', c.a_x_f_mps2, 'ahf', c.a_h_f_mps2, ...
            'T_task', c.t_total_s, 'theta_initial_deg', c.theta_initial_deg); %#ok<NASGU>
        run(fullfile(this_dir, 'run_realtime_replan_closedloop_shaped.m'));
        metrics = GJ_REALTIME_LAST_METRICS; %#ok<NODEF>
        sim = GJ_REALTIME_LAST_SIM; %#ok<NODEF>
    end
    row.closedloop_success = logical(get_metric_scalar(metrics, 'tracking_success'));
    row.closedloop_final_x_error_m = get_metric_scalar(metrics, 'final_x_error_m');
    row.closedloop_final_altitude_error_m = get_metric_scalar(metrics, 'final_altitude_error_m');
    row.closedloop_final_Va_mps = get_metric_scalar(metrics, 'final_Va_mps');
    row.closedloop_max_throttle = get_metric_scalar(metrics, 'max_throttle');
    row.closedloop_max_pitch_moment_fraction = get_metric_scalar(metrics, 'max_pitch_moment_fraction');
    row.closedloop_max_abs_elevon_deg = get_metric_scalar(metrics, 'max_abs_elevon_deg');
    row.closedloop_accept_count = get_metric_scalar(metrics, 'accept_count');
    row.closedloop_reject_count = get_metric_scalar(metrics, 'reject_count');
    row.closedloop_validator_fail_count = get_metric_scalar(metrics, 'validator_fail_count');
    artifact.closedloop_metrics = metrics;
    artifact.closedloop_sim = sim;
    [row, artifact] = evaluate_realtime_preview_agreement(row, artifact, c, envelope_cfg);
catch ME
    row.closedloop_success = false;
    row.fail_reason = append_fail(row.fail_reason, "closedloop_error");
    artifact.closedloop_error = ME;
    fprintf('  closed-loop failed: %s\n', ME.message);
end
if ~row.closedloop_success
    row.fail_reason = append_fail(row.fail_reason, "closedloop_fail");
end
end

function [row, artifact] = evaluate_realtime_preview_agreement(row, artifact, c, cfg)
if ~isfield(artifact, 'sample_qp') || ~isfield(artifact, 'ref_qp') ...
        || ~isfield(artifact, 'closedloop_sim')
    return;
end
sim = artifact.closedloop_sim;
sample_qp = artifact.sample_qp;
ref_qp = artifact.ref_qp;
if ~isfield(sim, 'kkt_preview_x_ref_m') || ~isfield(sim, 'kkt_preview_h_ref_m')
    row.fail_reason = append_fail(row.fail_reason, "missing_realtime_kkt_preview");
    return;
end
t = sim.t(:).';
valid = isfinite(t) & t <= c.t_total_s + 1e-9 ...
    & isfinite(sim.kkt_preview_x_ref_m) & isfinite(sim.kkt_preview_h_ref_m);
if ~any(valid)
    row.fail_reason = append_fail(row.fail_reason, "empty_realtime_kkt_preview");
    return;
end
t_valid = t(valid);
qp_x = interp1(sample_qp.t, sample_qp.p(1, :), t_valid, 'linear', 'extrap');
qp_h = interp1(sample_qp.t, -sample_qp.p(3, :), t_valid, 'linear', 'extrap');
qp_Va = interp1(sample_qp.t, ref_qp.Va_ref_mps, t_valid, 'linear', 'extrap');
rt_x = sim.kkt_preview_x_ref_m(valid);
rt_h = sim.kkt_preview_h_ref_m(valid);
if isfield(sim, 'kkt_preview_path_speed_mps')
    rt_Va = sim.kkt_preview_path_speed_mps(valid);
else
    rt_Va = sim.kkt_preview_Va_ref_mps(valid);
end
dx = rt_x - qp_x;
dh = rt_h - qp_h;
dVa = rt_Va - qp_Va;
path_error = hypot(dx, dh);
row.realtime_kkt_rmse_x_m = sqrt(mean(dx.^2));
row.realtime_kkt_rmse_h_m = sqrt(mean(dh.^2));
row.realtime_kkt_rmse_Va_mps = sqrt(mean(dVa.^2));
row.realtime_kkt_max_abs_x_m = max(abs(dx));
row.realtime_kkt_max_abs_h_m = max(abs(dh));
row.realtime_kkt_rmse_path_m = sqrt(mean(path_error.^2));
row.realtime_kkt_max_abs_path_m = max(path_error);
row.realtime_kkt_endpoint_x_error_m = dx(end);
row.realtime_kkt_endpoint_h_error_m = dh(end);
path_scale = max(hypot(c.x_f_m, c.h_f_m), eps);
row.realtime_kkt_norm_rmse_path_pct = 100 * row.realtime_kkt_rmse_path_m / path_scale;
row.realtime_kkt_fit_score = 100 * max(0, ...
    1 - row.realtime_kkt_rmse_path_m / cfg.kkt_fit_score_zero_rmse_m);
row.realtime_kkt_agreement_pass = row.realtime_kkt_rmse_x_m <= cfg.kkt_rmse_x_pass_m ...
    && row.realtime_kkt_rmse_h_m <= cfg.kkt_rmse_h_pass_m ...
    && row.realtime_kkt_max_abs_h_m <= cfg.kkt_max_abs_h_pass_m;
if ~row.realtime_kkt_agreement_pass
    row.fail_reason = append_fail(row.fail_reason, "realtime_kkt_qp_mismatch");
end
artifact.realtime_preview_agreement = struct('t', t_valid, 'dx', dx, 'dh', dh, ...
    'dVa', dVa, 'path_error', path_error);
end

function s = append_fail(s, item)
if strlength(s) == 0
    s = string(item);
else
    s = s + ";" + string(item);
end
end

function [traj, exitflag, info] = solve_constrained(c, cfg, param)
p0 = [0, 0, 0];
pf = [c.x_f_m, 0, -c.h_f_m];
release = release_accel_boundary(c, cfg, param);
opts = endpoint_opts(c, cfg, release);
ineq = struct();
ineq.n_check = cfg.n_check;
ineq.h_start_m = 0;
ineq.h_f_m = c.h_f_m;
ineq.h_shape_p = c.h_shape_p;
ineq.h_upper_margin = cfg.h_upper_margin;
ineq.h_upper_progress_enable = cfg.h_upper_progress_enable;
ineq.h_upper_progress_tau = cfg.h_upper_progress_tau;
ineq.h_upper_progress_ratio = cfg.h_upper_progress_ratio;
ineq.h_upper_progress_power = cfg.h_upper_progress_power;
ineq.gamma_max_deg = c.gamma_max_deg;
ineq.x_monotonic = cfg.x_monotonic;
ineq.h_monotonic = cfg.h_monotonic;
ineq.ax_min_initial = cfg.ax_min_initial;
ineq.ax_min_frac = cfg.ax_min_frac;
ineq.vx_min_late = cfg.pass.min_late_Va;
ineq.vx_min_late_start_frac = cfg.late_Va_start_ratio;
ineq.slack_weight = cfg.slack_weight;
ineq.slack_pass_tol = cfg.qp_slack_pass_tol;
[traj, exitflag, info] = gj_solve_min_snap_constrained(p0, pf, c.t_total_s, opts, ineq);
end

function traj = solve_endpoint_fast_shaped(c, cfg, param)
p0 = [0, 0, 0];
pf = [c.x_f_m, 0, -c.h_f_m];
release = release_accel_boundary(c, cfg, param);
opts = endpoint_opts(c, cfg, release);
opts.shape_h_tau = cfg.shaped.h_tau;
opts.shape_h_ratio = cfg.shaped.h_ratio;
opts.shape_h_weight = cfg.shaped.h_weight;
opts.shape_vx_enable = cfg.shaped.vx_enable;
opts.shape_vx_tau = cfg.shaped.vx_tau;
opts.shape_vx_target_mps = cfg.shaped.vx_target_mps;
opts.shape_vx_weight = cfg.shaped.vx_weight;
traj = gj_solve_min_snap_endpoint_fast_shaped(p0, pf, c.t_total_s, opts);
end

function opts = endpoint_opts(c, cfg, release)
opts = struct();
opts.v0 = [0, 0, 0];
opts.a0 = release.a_start_ned(:).';
opts.j0 = [0, 0, 0];
opts.vf = [c.V_f_mps, 0, 0];
opts.af = [c.a_x_f_mps2, 0, -c.a_h_f_mps2];
opts.jf = [0, 0, 0];
opts.poly_order = cfg.poly_order;
opts.coeff_regularization = cfg.coeff_regularization;
opts.enforce_end_accel = true;
end

function release = release_accel_boundary(c, cfg, param)
theta0 = deg2rad(c.theta_initial_deg);
at = cfg.release.thrust_accel_mps2;
if isfield(c, 'release_thrust_accel_mps2') && c.release_thrust_accel_mps2 > 0
    at = c.release_thrust_accel_mps2;
end
ax0 = at * cos(theta0);
ah0 = at * sin(theta0) - param.g;
release = struct();
release.a_start_ned = [ax0; 0; -ah0];
end

function ref = derive_reference(c, sample, cfg, param)
t = sample.t;
vx = sample.v(1, :);
vz = sample.v(3, :);
ax = sample.a(1, :);
az = sample.a(3, :);
jx = sample.j(1, :);
jz = sample.j(3, :);
h_dot = -vz;
h_ddot = -az;
h_jerk = -jz;

path_speed = hypot(vx, h_dot);
path_speed(1) = 0;
gamma = atan2(h_dot, max(vx, 1e-9));
gamma_dot = (vx .* h_ddot - h_dot .* ax) ./ max(path_speed.^2, 0.5^2);

Va_for_aero = max(path_speed, cfg.Va_aero_floor_mps);
lift_specific = max(Va_for_aero .* gamma_dot + param.g * cos(gamma), 0);
qbar = 0.5 * param.rho .* Va_for_aero.^2;
CL_req = param.m .* lift_specific ./ max(qbar * param.S, eps);
alpha_aero = invert_cl_to_alpha(CL_req, cfg, param, c.theta_initial_deg);
theta_aero = rad2deg(gamma) + alpha_aero;

force_x = max(ax, 0.2);
force_h = h_ddot + param.g;
force_norm = hypot(force_x, force_h);
theta_force = rad2deg(atan2(force_h, force_x));
blend = smoothstep((path_speed - 3.0) / 5.0);
theta_ref_deg = (1 - blend) .* theta_force + blend .* theta_aero;
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg);
theta_ref_deg = min(max(theta_ref_deg, cfg.theta_min_deg), cfg.theta_max_deg);
theta_ref_deg = smooth_signal(theta_ref_deg, cfg.theta_smooth_window);
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg);
theta_ref_deg = min(max(theta_ref_deg, cfg.theta_min_deg), cfg.theta_max_deg);
theta_ref_deg(end) = min(max(theta_ref_deg(end), cfg.final_theta_min_deg), cfg.final_theta_max_deg);
alpha_ref_deg = theta_ref_deg - rad2deg(gamma);

theta_rad = deg2rad(theta_ref_deg);
theta_rate = gradient(theta_rad, t);
theta_accel = gradient(theta_rate, t);

specific_force = force_norm;
throttle_est = specific_force / max(cfg.release.thrust_accel_mps2, eps);
throttle_est = min(max(throttle_est, 0), 1.5);
specific_force_rate = (force_x .* jx + force_h .* h_jerk) ./ max(force_norm, 0.5);
throttle_rate_est = specific_force_rate / max(cfg.release.thrust_accel_mps2, eps);

ref = struct();
ref.gamma_deg = rad2deg(gamma);
ref.alpha_ref_deg = alpha_ref_deg;
ref.theta_ref_deg = theta_ref_deg;
ref.theta_rate_degps = rad2deg(theta_rate);
ref.theta_accel_degps2 = rad2deg(theta_accel);
ref.Va_ref_mps = path_speed;
ref.forward_speed_mps = vx;
ref.throttle_est = throttle_est;
ref.throttle_rate_est_per_s = throttle_rate_est;
ref.pitch_moment_est_Nm = param.J(2, 2) .* theta_accel;
ref.pitch_moment_fraction = abs(ref.pitch_moment_est_Nm) ./ max(param.moment_max(2), eps);
end

function m = evaluate_traj(c, sample, ref, cfg, traj, exitflag, info)
x = sample.p(1, :);
h = -sample.p(3, :);
t = sample.t;
late_idx = t >= cfg.late_Va_start_ratio * c.t_total_s - eps;
h_upper = height_upper_bound(c, cfg, t / c.t_total_s);
h_upper_violation = max(max(h - h_upper, 0));

m = struct();
m.qp_exitflag = exitflag;
m.qp_max_slack = get_info_scalar(info, 'max_slack');
m.hard_ineq_max_violation = get_traj_scalar(traj, 'hard_ineq_max_violation');
m.height_at_75 = interp1(t, h, 0.75 * c.t_total_s, 'linear') / c.h_f_m;
m.height_at_80 = interp1(t, h, 0.80 * c.t_total_s, 'linear') / c.h_f_m;
m.min_late_Va = min(ref.Va_ref_mps(late_idx));
m.max_gamma = max(ref.gamma_deg);
m.max_throttle = max(ref.throttle_est);
m.max_pitch_moment = max(ref.pitch_moment_fraction);
m.x_monotonic = min(diff(x)) >= cfg.min_dx_m;
m.h_monotonic = min(diff(h)) >= cfg.min_dh_m;
m.h_upper_violation = h_upper_violation;
end

function pass = semantic_pass(m, cfg)
pass = m.min_late_Va >= cfg.pass.min_late_Va ...
    && m.height_at_75 < cfg.pass.height_75_max ...
    && m.height_at_80 < cfg.pass.height_80_max ...
    && m.max_gamma < cfg.pass.max_gamma ...
    && m.max_throttle <= cfg.pass.max_throttle ...
    && m.max_pitch_moment <= cfg.pass.max_pitch_moment ...
    && m.x_monotonic ...
    && m.h_monotonic ...
    && m.h_upper_violation <= cfg.pass.h_upper_violation;
end

function h_upper = height_upper_bound(c, cfg, tau)
terminal_upper = c.h_f_m + cfg.h_upper_margin;
tau_gate = min(max(cfg.h_upper_progress_tau, 1e-3), 0.999);
ratio_gate = min(max(cfg.h_upper_progress_ratio, 0.05), 1.0);
power = max(cfg.h_upper_progress_power, 0.05);
ratio = zeros(size(tau));
before = tau <= tau_gate;
ratio(before) = ratio_gate .* (tau(before) ./ tau_gate).^power;
s = (tau(~before) - tau_gate) ./ (1 - tau_gate);
ratio(~before) = ratio_gate + (1 - ratio_gate) .* s;
h_upper = min(terminal_upper, c.h_f_m .* ratio);
end

function alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, alpha_initial_deg)
alpha_grid_deg = linspace(cfg.alpha_min_deg, cfg.alpha_max_deg, 721);
alpha_grid_rad = deg2rad(alpha_grid_deg);
if isfield(param, 'aero_fullalpha_arr') && isfield(param.aero, 'CL_full_arr')
    CL_grid = interp1(param.aero_fullalpha_arr, param.aero.CL_full_arr, ...
        alpha_grid_rad, 'linear', 'extrap');
else
    CL_grid = interp1(param.bigalpha_arr, param.aero.CL_arr, ...
        alpha_grid_rad, 'linear', 'extrap');
end
alpha_deg = zeros(size(CL_req));
prev_alpha = min(max(alpha_initial_deg, cfg.alpha_min_deg), cfg.alpha_max_deg);
for i = 1:numel(CL_req)
    continuity_penalty = 0.002 * abs(alpha_grid_deg - prev_alpha);
    [~, idx] = min(abs(CL_grid - CL_req(i)) + continuity_penalty);
    alpha_deg(i) = alpha_grid_deg(idx);
    prev_alpha = alpha_deg(i);
end
end

function theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg)
if ~isfield(cfg, 'theta_profile') || ~cfg.theta_profile.enable
    return;
end
tau = (t - t(1)) / max(t(end) - t(1), eps);
theta0 = c.theta_initial_deg;
theta_peak = c.theta_peak_deg;
theta_final = cfg.theta_profile.final_deg;
peak_tau = cfg.theta_profile.peak_time_ratio;
hold_tau = cfg.theta_profile.hold_until_ratio;
rise = smoothstep(tau / max(peak_tau, eps));
rise_shape = theta0 + (theta_peak - theta0) .* rise;
drop_progress = smoothstep((tau - hold_tau) / max(1 - hold_tau, eps));
drop_shape = theta_peak + (theta_final - theta_peak) .* drop_progress;
shape = rise_shape;
shape(tau >= peak_tau) = theta_peak;
shape(tau >= hold_tau) = drop_shape(tau >= hold_tau);
correction = theta_ref_deg - shape;
correction = min(max(correction, -cfg.theta_profile.path_correction_limit_deg), ...
    cfg.theta_profile.path_correction_limit_deg);
theta_ref_deg = shape + cfg.theta_profile.path_correction_weight .* correction;
theta_ref_deg(1) = theta0;
theta_ref_deg(end) = theta_final;
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x .* x .* (3 - 2 .* x);
end

function y = smooth_signal(x, window)
if window <= 1
    y = x;
    return;
end
window = max(3, 2 * floor(window / 2) + 1);
y = movmean(x, window, 'Endpoints', 'shrink');
end

function v = get_info_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end

function v = get_traj_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end

function v = get_metric_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end

function plot_envelope(summary, cfg, fig_dir)
theta = summary.theta_initial_deg;
f = figure('Color', 'w', 'Position', [80, 80, 1100, 760]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(theta, summary.qp_soft_semantic_pass, 'o-', theta, summary.realtime_kkt_agreement_pass, 's-', ...
    theta, summary.closedloop_success, '^-', 'LineWidth', 1.5);
grid on; ylim([-0.1, 1.1]); xlabel('initial support pitch angle / deg'); ylabel('pass');
legend('soft constrained QP', 'realtime KKT preview vs QP', 'closed loop', 'Location', 'best');
title('layer pass/fail');

nexttile;
plot(theta, summary.realtime_kkt_rmse_x_m, 'o-', ...
    theta, summary.realtime_kkt_rmse_h_m, 's-', ...
    theta, summary.realtime_kkt_rmse_path_m, '^-', 'LineWidth', 1.5);
yline(cfg.kkt_rmse_x_pass_m, 'k--');
yline(cfg.kkt_rmse_h_pass_m, 'k:');
grid on; xlabel('initial support pitch angle / deg'); ylabel('RMSE');
legend('x RMSE / m', 'h RMSE / m', 'path RMSE / m', 'Location', 'best');
title('raw realtime KKT preview agreement with QP');

nexttile;
plot(theta, summary.qp_max_gamma_deg, 'o-', theta, summary.qp_max_throttle, 's-', ...
    theta, summary.qp_max_pitch_moment, '^-', 'LineWidth', 1.5);
yline(cfg.pass.max_gamma, 'k--');
yline(cfg.pass.max_throttle, 'k:');
yline(cfg.pass.max_pitch_moment, 'k-.');
grid on; xlabel('initial support pitch angle / deg'); ylabel('value');
legend('max gamma / deg', 'max throttle', 'max pitch moment frac', 'Location', 'best');
title('QP semantic margins');

nexttile;
plot(theta, summary.closedloop_final_x_error_m, 'o-', ...
    theta, summary.closedloop_final_altitude_error_m, 's-', ...
    theta, summary.closedloop_final_Va_mps, '^-', 'LineWidth', 1.5);
grid on; xlabel('initial support pitch angle / deg'); ylabel('closed-loop metric');
legend('final x error / m', 'final h error / m', 'final Va / m/s', 'Location', 'best');
title('closed-loop terminal result');

saveas(f, fullfile(fig_dir, 'initial_support_angle_envelope.png'));
savefig(f, fullfile(fig_dir, 'initial_support_angle_envelope.fig'));
end

function write_report(summary, cfg, out_dir)
full_chain = summary.qp_soft_semantic_pass & summary.realtime_kkt_agreement_pass & summary.closedloop_success;
planning_chain = summary.qp_soft_semantic_pass & summary.realtime_kkt_agreement_pass;
qp_chain = summary.qp_soft_semantic_pass;
strict_qp_chain = summary.qp_semantic_pass;
qp_solved_chain = summary.qp_solved;
realtime_kkt_chain = summary.realtime_kkt_agreement_pass;
closedloop_chain = summary.closedloop_success;

txt = strings(0, 1);
txt(end + 1) = "# Initial support angle envelope";
txt(end + 1) = "";
txt(end + 1) = sprintf("- Scanned theta0: %s deg.", mat2str(summary.theta_initial_deg'));
txt(end + 1) = sprintf("- QP solver solved range, allowing soft slack: %s.", range_text(summary.theta_initial_deg(qp_solved_chain)));
txt(end + 1) = sprintf("- Strict no-slack QP semantic range: %s.", range_text(summary.theta_initial_deg(strict_qp_chain)));
txt(end + 1) = sprintf("- Current soft-QP semantic range: %s.", range_text(summary.theta_initial_deg(qp_chain)));
txt(end + 1) = sprintf("- Raw realtime KKT preview agreement range: %s.", range_text(summary.theta_initial_deg(realtime_kkt_chain)));
txt(end + 1) = sprintf("- Closed-loop success range only: %s.", range_text(summary.theta_initial_deg(closedloop_chain)));
txt(end + 1) = sprintf("- Soft-QP to raw realtime KKT preview range: %s.", range_text(summary.theta_initial_deg(planning_chain)));
txt(end + 1) = sprintf("- Full closed-loop range: %s.", range_text(summary.theta_initial_deg(full_chain)));
txt(end + 1) = "";
txt(end + 1) = sprintf("Raw realtime KKT preview agreement criterion: RMSE x <= %.2f m, RMSE h <= %.2f m, max |h error| <= %.2f m.", ...
    cfg.kkt_rmse_x_pass_m, cfg.kkt_rmse_h_pass_m, cfg.kkt_max_abs_h_pass_m);
txt(end + 1) = sprintf("KKT-QP fit score: 100 * max(0, 1 - path_RMSE / %.2f m), where path_RMSE = RMS(sqrt(dx^2 + dh^2)); higher is better.", ...
    cfg.kkt_fit_score_zero_rmse_m);
txt(end + 1) = "";
txt(end + 1) = "## Per-angle summary";
txt(end + 1) = "";
txt(end + 1) = "| theta0 deg | soft QP | realtime KKT agreement | KKT path RMSE m | KKT fit score | closed loop | final x err m | final h err m | fail reason |";
txt(end + 1) = "|---:|:---:|:---:|---:|---:|:---:|---:|---:|---|";
for i = 1:height(summary)
    txt(end + 1) = sprintf("| %.1f | %d | %d | %.3f | %.1f | %d | %.3f | %.3f | %s |", ...
        summary.theta_initial_deg(i), summary.qp_soft_semantic_pass(i), ...
        summary.realtime_kkt_agreement_pass(i), ...
        summary.realtime_kkt_rmse_path_m(i), summary.realtime_kkt_fit_score(i), ...
        summary.closedloop_success(i), summary.closedloop_final_x_error_m(i), ...
        summary.closedloop_final_altitude_error_m(i), ...
        string(summary.fail_reason(i)));
end
fid = fopen(fullfile(out_dir, 'initial_support_angle_envelope_report.md'), 'w');
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', txt);
end

function s = range_text(vals)
vals = vals(isfinite(vals));
if isempty(vals)
    s = "none in scanned grid";
elseif numel(vals) == 1
    s = sprintf('%.1f deg only', vals(1));
else
    s = sprintf('%.1f to %.1f deg on scanned grid', min(vals), max(vals));
end
end
