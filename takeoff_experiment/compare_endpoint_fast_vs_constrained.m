%% compare_endpoint_fast_vs_constrained.m
% Compare the realtime endpoint-fast 9th-order trajectory against the
% offline constrained-QP best case on the same endpoint and time grid.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

out_dir = fullfile(gj_dir, 'results', 'compare_endpoint_fast');
fig_dir = fullfile(out_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

cfg = compare_config();
param = init_param_zx_fw_ctrl();
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.fw_gamma_max = 70 * param.D2R;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.28;
param.moment_max = [2.4; 3.4; 0.0];

c = best_case();
t = linspace(0, c.t_total_s, cfg.n_eval);

fprintf('===== Compare endpoint-fast vs constrained QP =====\n');
fprintf('Case: x=%.1f h=%.1f Vf=%.1f axf=%.1f ahf=%.1f T=%.1f h_p=%.1f gamma=%.1f\n', ...
    c.x_f_m, c.h_f_m, c.V_f_mps, c.a_x_f_mps2, c.a_h_f_mps2, ...
    c.t_total_s, c.h_shape_p, c.gamma_max_deg);

t_solve = tic;
[traj_constrained, exitflag_constrained, info_constrained] = solve_constrained(c, cfg, param);
time_constrained_s = toc(t_solve);
[traj_fast, time_fast_s] = time_endpoint_solver(@() solve_endpoint_fast(c, cfg, param));
[traj_fast_shaped, time_fast_shaped_s] = time_endpoint_solver(@() solve_endpoint_fast_shaped(c, cfg, param));

sample_constrained = gj_eval_traj(traj_constrained, t);
sample_fast = gj_eval_traj(traj_fast, t);
sample_fast_shaped = gj_eval_traj(traj_fast_shaped, t);
ref_constrained = derive_reference(c, sample_constrained, cfg, param);
ref_fast = derive_reference(c, sample_fast, cfg, param);
ref_fast_shaped = derive_reference(c, sample_fast_shaped, cfg, param);

metrics_constrained = evaluate_traj("constrained_qp", c, sample_constrained, ...
    ref_constrained, cfg, traj_constrained, exitflag_constrained, info_constrained);
metrics_fast = evaluate_traj("endpoint_fast", c, sample_fast, ...
    ref_fast, cfg, traj_fast, 1, struct());
metrics_fast_shaped = evaluate_traj("endpoint_fast_shaped", c, sample_fast_shaped, ...
    ref_fast_shaped, cfg, traj_fast_shaped, 1, struct());
metrics_fast.endpoint_pass = endpoint_fast_pass(metrics_fast, cfg);
metrics_fast_shaped.endpoint_pass = endpoint_fast_pass(metrics_fast_shaped, cfg);
metrics_constrained.endpoint_pass = false;
metrics_constrained.solve_time_s = time_constrained_s;
metrics_fast.solve_time_s = time_fast_s;
metrics_fast_shaped.solve_time_s = time_fast_shaped_s;

metrics = struct2table([metrics_constrained; metrics_fast; metrics_fast_shaped]);
writetable(metrics, fullfile(out_dir, 'compare_metrics.csv'));
save(fullfile(out_dir, 'compare_endpoint_fast_log.mat'), ...
    'cfg', 'param', 'c', 't', 'traj_constrained', 'traj_fast', 'traj_fast_shaped', ...
    'sample_constrained', 'sample_fast', 'sample_fast_shaped', ...
    'ref_constrained', 'ref_fast', 'ref_fast_shaped', ...
    'metrics', 'info_constrained');

plot_compare(c, sample_constrained, ref_constrained, ...
    sample_fast, ref_fast, sample_fast_shaped, ref_fast_shaped, cfg, fig_dir);

disp(metrics(:, {'method', 'endpoint_pass', 'height_at_50', 'height_at_75', ...
    'height_at_80', 'min_late_Va', 'max_gamma', 'max_throttle', ...
    'max_pitch_moment', 'x_monotonic', 'h_monotonic', 'h_upper_violation', ...
    'solve_time_s'}));
fprintf('Saved: %s\n', fullfile(out_dir, 'compare_metrics.csv'));
fprintf('Saved figures to: %s\n', fig_dir);
fprintf('endpoint-fast pass = %d\n', metrics_fast.endpoint_pass);
fprintf('endpoint-fast-shaped pass = %d\n', metrics_fast_shaped.endpoint_pass);
fprintf('===== Compare complete =====\n');

function c = best_case()
c = struct();
c.theta_initial_deg = 40;
c.x_f_m = 40;
c.h_f_m = 10;
c.V_f_mps = 9;
c.a_x_f_mps2 = 1;
c.a_h_f_mps2 = 0;
c.t_total_s = 5.5;
c.h_shape_p = 1.0;
c.gamma_max_deg = 65;
c.theta_peak_deg = 55;
c.release_thrust_accel_mps2 = 20;
end

function cfg = compare_config()
cfg = struct();
cfg.poly_order = 9;
cfg.n_eval = 260;
cfg.n_check = 120;
cfg.coeff_regularization = 1e-7;
cfg.shaped.h_tau = [0.75, 0.80];
cfg.shaped.h_ratio = [0.80, 0.85];
cfg.shaped.h_weight = [5.0e7, 5.0e7];
cfg.shaped.vx_enable = true;
cfg.shaped.vx_tau = 0.60;
cfg.shaped.vx_target_mps = 8.8;
cfg.shaped.vx_weight = 8.0e7;

cfg.release.thrust_accel_mps2 = 22.0;
cfg.h_upper_margin = 0.25;
cfg.h_upper_progress_enable = true;
cfg.h_upper_progress_tau = 0.85;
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
cfg.theta_profile.peak_deg = 65;
cfg.theta_profile.peak_time_ratio = 0.30;
cfg.theta_profile.hold_until_ratio = 0.46;
cfg.theta_profile.final_deg = 8;
cfg.theta_profile.path_correction_weight = 0.18;
cfg.theta_profile.path_correction_limit_deg = 5.0;
cfg.final_theta_min_deg = -4;
cfg.final_theta_max_deg = 15;
cfg.alpha_min_deg = -6;
cfg.alpha_max_deg = 85;

cfg.pass.min_late_Va = 8.0;
cfg.pass.height_50_min = 0.60;
cfg.pass.height_50_max = 0.75;
cfg.pass.height_75_min = 0.72;
cfg.pass.height_75_max = 0.88;
cfg.pass.height_80_min = 0.78;
cfg.pass.height_80_max = 0.92;
cfg.pass.max_gamma = 40;
cfg.pass.max_throttle = 0.95;
cfg.pass.max_pitch_moment = 0.8;
cfg.pass.h_upper_violation = 0.25;

cfg.min_dx_m = -1e-7;
cfg.min_dh_m = -1e-7;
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

function traj = solve_endpoint_fast(c, cfg, param)
p0 = [0, 0, 0];
pf = [c.x_f_m, 0, -c.h_f_m];
release = release_accel_boundary(c, cfg, param);
opts = endpoint_opts(c, cfg, release);
traj = gj_solve_min_snap_endpoint_fast(p0, pf, c.t_total_s, opts);
end

function [traj, median_time_s] = time_endpoint_solver(solver_fn)
for i = 1:5
    traj = solver_fn();
end
times = zeros(20, 1);
for i = 1:numel(times)
    t_start = tic;
    traj = solver_fn();
    times(i) = toc(t_start);
end
median_time_s = median(times);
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

function m = evaluate_traj(method, c, sample, ref, cfg, traj, exitflag, info)
x = sample.p(1, :);
h = -sample.p(3, :);
t = sample.t;
late_idx = t >= cfg.late_Va_start_ratio * c.t_total_s - eps;

h_upper = height_upper_bound(c, cfg, t / c.t_total_s);
h_upper_violation = max(max(h - h_upper, 0));

m = struct();
m.method = char(method);
m.endpoint_pass = false;
m.qp_exitflag = exitflag;
m.qp_max_slack = get_info_scalar(info, 'max_slack');
m.qp_slack_l1 = get_info_scalar(info, 'slack_l1');
m.hard_ineq_max_violation = get_traj_scalar(traj, 'hard_ineq_max_violation');
m.height_at_50 = interp1(t, h, 0.50 * c.t_total_s, 'linear') / c.h_f_m;
m.height_at_75 = interp1(t, h, 0.75 * c.t_total_s, 'linear') / c.h_f_m;
m.height_at_80 = interp1(t, h, 0.80 * c.t_total_s, 'linear') / c.h_f_m;
m.min_late_Va = min(ref.Va_ref_mps(late_idx));
m.max_gamma = max(ref.gamma_deg);
m.max_throttle = max(ref.throttle_est);
m.max_pitch_moment = max(ref.pitch_moment_fraction);
m.x_monotonic = min(diff(x)) >= cfg.min_dx_m;
m.h_monotonic = min(diff(h)) >= cfg.min_dh_m;
m.min_dx_m = min(diff(x));
m.min_dh_m = min(diff(h));
m.h_upper_violation = h_upper_violation;
m.final_h_m = h(end);
m.final_x_m = x(end);
m.final_Va = ref.Va_ref_mps(end);
m.max_h_m = max(h);
end

function pass = endpoint_fast_pass(m, cfg)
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
if ~cfg.h_upper_progress_enable
    h_upper = terminal_upper * ones(size(tau));
    return;
end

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
theta_peak = cfg.theta_profile.peak_deg;
if isfield(c, 'theta_peak_deg') && c.theta_peak_deg > 0
    theta_peak = c.theta_peak_deg;
end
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

function plot_compare(c, sample_qp, ref_qp, sample_fast, ref_fast, sample_shaped, ref_shaped, cfg, fig_dir)
t = sample_qp.t;
x_qp = sample_qp.p(1, :);
h_qp = -sample_qp.p(3, :);
x_fast = sample_fast.p(1, :);
h_fast = -sample_fast.p(3, :);
x_shaped = sample_shaped.p(1, :);
h_shaped = -sample_shaped.p(3, :);
h_upper = height_upper_bound(c, cfg, t / c.t_total_s);

fig = figure('Color', 'w', 'Position', [80, 80, 1360, 820]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x_qp, h_qp, 'b-', 'LineWidth', 1.8); hold on;
plot(x_fast, h_fast, 'r--', 'LineWidth', 1.8);
plot(x_shaped, h_shaped, 'g-.', 'LineWidth', 1.8);
plot(c.x_f_m, c.h_f_m, 'ko', 'MarkerFaceColor', 'k'); grid on;
xlabel('x / m'); ylabel('h / m'); title('x-h');
legend('constrained QP', 'endpoint fast', 'endpoint fast shaped', 'target', 'Location', 'best');

nexttile;
plot(t, h_qp, 'b-', t, h_fast, 'r--', t, h_shaped, 'g-.', 'LineWidth', 1.6); hold on;
plot(t, h_upper, 'k:', 'LineWidth', 1.2); yline(c.h_f_m, 'k--'); grid on;
xlabel('t / s'); ylabel('h / m'); title('height');
legend('constrained QP', 'endpoint fast', 'endpoint fast shaped', 'h upper', 'target', 'Location', 'best');

nexttile;
plot(t, ref_qp.Va_ref_mps, 'b-', t, ref_fast.Va_ref_mps, 'r--', ...
    t, ref_shaped.Va_ref_mps, 'g-.', 'LineWidth', 1.6); hold on;
yline(cfg.pass.min_late_Va, 'k:'); grid on;
xlabel('t / s'); ylabel('V_a / m/s'); title('airspeed');
legend('constrained QP', 'endpoint fast', 'endpoint fast shaped', '8 m/s', 'Location', 'best');

nexttile;
plot(t, ref_qp.gamma_deg, 'b-', t, ref_fast.gamma_deg, 'r--', ...
    t, ref_shaped.gamma_deg, 'g-.', 'LineWidth', 1.6); hold on;
yline(cfg.pass.max_gamma, 'k:'); grid on;
xlabel('t / s'); ylabel('\gamma / deg'); title('path angle');
legend('constrained QP', 'endpoint fast', 'endpoint fast shaped', '40 deg', 'Location', 'best');

nexttile;
plot(t, ref_qp.theta_ref_deg, 'b-', t, ref_fast.theta_ref_deg, 'r--', ...
    t, ref_shaped.theta_ref_deg, 'g-.', 'LineWidth', 1.6); grid on;
xlabel('t / s'); ylabel('\theta_{ref} / deg'); title('theta ref');
legend('constrained QP', 'endpoint fast', 'endpoint fast shaped', 'Location', 'best');

nexttile;
yyaxis left;
plot(t, ref_qp.throttle_est, 'b-', t, ref_fast.throttle_est, 'r--', ...
    t, ref_shaped.throttle_est, 'g-.', 'LineWidth', 1.6); hold on;
yline(cfg.pass.max_throttle, 'k:');
ylabel('throttle est');
yyaxis right;
plot(t, ref_qp.pitch_moment_fraction, 'c-', t, ref_fast.pitch_moment_fraction, 'm--', ...
    t, ref_shaped.pitch_moment_fraction, 'Color', [0.2, 0.55, 0.2], 'LineStyle', ':', 'LineWidth', 1.2);
yline(cfg.pass.max_pitch_moment, 'k-.');
ylabel('pitch moment fraction');
grid on; xlabel('t / s'); title('throttle and pitch moment');
legend('QP throttle', 'fast throttle', 'shaped throttle', 'thr limit', ...
    'QP moment', 'fast moment', 'shaped moment', 'moment limit', ...
    'Location', 'best');

sgtitle('Endpoint-fast / shaped vs constrained QP, same best-case endpoints');
exportgraphics(fig, fullfile(fig_dir, 'endpoint_fast_vs_constrained.png'), 'Resolution', 180);
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 .* x);
end

function y = smooth_signal(x, window)
window = max(1, round(window));
if window <= 1 || numel(x) < 3
    y = x;
    return;
end
kernel = ones(1, window) / window;
pad = floor(window / 2);
xpad = [repmat(x(1), 1, pad), x, repmat(x(end), 1, pad)];
y = conv(xpad, kernel, 'valid');
y = y(1:numel(x));
end

function value = get_info_scalar(info, name)
if isstruct(info) && isfield(info, name)
    value = info.(name);
else
    value = NaN;
end
end

function value = get_traj_scalar(traj, name)
if isstruct(traj) && isfield(traj, name)
    value = traj.(name);
else
    value = NaN;
end
end
