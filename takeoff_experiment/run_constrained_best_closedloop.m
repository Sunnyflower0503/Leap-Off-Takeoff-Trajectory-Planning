%% run_constrained_best_closedloop.m
% Track the current best constrained minimum-snap takeoff path with the
% copied ZX fixed-wing model and controller.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

openloop_dir = fullfile(gj_dir, 'results', 'takeoff_constrained_openloop');
summary_file = fullfile(openloop_dir, 'takeoff_constrained_openloop_summary.csv');
out_dir = fullfile(gj_dir, 'results', 'takeoff_constrained_closedloop');
fig_dir = fullfile(out_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

summary = readtable(summary_file, 'TextType', 'string');
summary = sortrows(summary, {'pass', 'score'}, {'descend', 'ascend'});
row = select_closedloop_candidate(summary);
c = table2struct(row);

cfg = default_closedloop_config();
param = init_closedloop_param();

fprintf('===== Constrained best closed-loop tracking =====\n');
fprintf('Case: %s\n', string(c.name));
fprintf('Target: x %.1f m, h %.1f m, V %.1f m/s, T %.2f s\n', ...
    c.x_f_m, c.h_f_m, c.V_f_mps, c.t_total_s);

[sim, metrics] = run_closedloop_case(c, cfg, param);
metrics_table = struct2table(metrics);
writetable(metrics_table, fullfile(out_dir, 'constrained_best_closedloop_metrics.csv'));
save(fullfile(out_dir, 'constrained_best_closedloop_log.mat'), ...
    'c', 'cfg', 'param', 'sim', 'metrics');

plot_tracking_result(c, sim, metrics, fig_dir);
plot_actuators(c, sim, metrics, fig_dir);

disp(metrics_table);
fprintf('Saved: %s\n', fullfile(out_dir, 'constrained_best_closedloop_metrics.csv'));
fprintf('Saved figures to: %s\n', fig_dir);
fprintf('===== Constrained best closed-loop tracking complete =====\n');

function cfg = default_closedloop_config()
cfg.n_ref_eval = 320;
cfg.Va_floor_mps = 8.0;
cfg.gamma_max_deg = 70;
cfg.theta_min_deg = -10;
cfg.theta_max_deg = 60;
cfg.theta_smooth_window = 21;
cfg.final_theta_min_deg = -4;
cfg.final_theta_max_deg = 15;
cfg.alpha_min_deg = -6;
cfg.alpha_max_deg = 85;
cfg.release.thrust_accel_mps2 = 22.0;
cfg.release.min_up_accel_mps2 = 0.2;

cfg.success.final_altitude_error_m = 2.5;
cfg.success.max_abs_altitude_error_m = 4.0;
cfg.success.final_x_error_m = 10.0;
cfg.success.final_Va_min_mps = 8.0;
cfg.success.max_main_throttle = 0.95;
cfg.command.max_main_throttle = 0.95;
cfg.success.max_abs_elevon_deg = 30.0;
cfg.success.max_abs_theta_error_deg = 45.0;
cfg.success.theta_min_deg = -6.0;
cfg.success.theta_max_deg = 45.0;
cfg.success.speed_floor_mps = 8.0;

cfg.adapter.use_throttle_adapter = true;
cfg.adapter.max_main_throttle = cfg.command.max_main_throttle;
cfg.adapter.Va_min_mps = 2.0;
cfg.adapter.Va_command_floor_mps = cfg.success.speed_floor_mps;
cfg.adapter.throttle_base = 0.54;
cfg.adapter.h_gain = 0.055;
cfg.adapter.h_dot_gain = 0.16;
cfg.adapter.Va_gain = 0.020;
cfg.adapter.x_gain = 0.24;
cfg.adapter.vx_gain = 0.45;
cfg.adapter.x_throttle_gain = 0.032;
cfg.adapter.vx_throttle_gain = 0.040;
cfg.adapter.boost_amp = 0.42;
cfg.adapter.boost_tau_s = 1.2;
cfg.adapter.ax_ff_gain = 0.030;
cfg.adapter.ah_ff_gain = 0.010;
end

function param = init_closedloop_param()
param = init_param_zx_fw_ctrl();
param.ground.enable = true;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.28;
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.fw_gamma_max = 70 * param.D2R;
param.moment_max = [2.4; 3.4; 0.0];
param.K_theta = diag([8.0, 9.5, 0.2]);
param.K_omega_p = diag([10.0, 12.5, 0.2]);
end

function row = select_closedloop_candidate(summary)
usable = summary( ...
    summary.max_throttle_est <= 0.95 ...
    & summary.height_at_75_ratio >= 0.80 ...
    & summary.height_at_80_ratio <= 0.92 ...
    & summary.min_late_Va_ref_mps >= 8.0 ...
    & summary.max_gamma_deg < 40.0, :);
target_time = usable(abs(usable.t_total_s - 5.5) < 1e-9, :);
if ~isempty(target_time)
    usable = target_time;
end
target_case = usable( ...
    abs(usable.V_f_mps - 8.5) < 1e-9 ...
    & abs(usable.a_x_f_mps2 - 0.0) < 1e-9 ...
    & abs(usable.release_thrust_accel_mps2 - 20.0) < 1e-9 ...
    & abs(usable.theta_peak_deg - 55.0) < 1e-9, :);
if ~isempty(target_case)
    usable = target_case;
end
if ~isempty(usable)
    usable = sortrows(usable, {'V_f_mps', 'qp_max_slack', 'score'}, {'ascend', 'ascend', 'ascend'});
    row = usable(1, :);
    return;
end
row = summary(1, :);
end

function [sim, metrics] = run_closedloop_case(c, cfg, param)
clear zx_fw_controller fw_attitude_control_law;

problem = build_constrained_problem(c, cfg, param);
t_end = problem.t_breaks(end);
tspan = 0:param.ctrl_dt:(t_end + 2.0);
if all(abs(tspan - t_end) > 1e-9)
    tspan = sort([tspan, t_end]);
end
n = numel(tspan);
t_eval = min(tspan, t_end);
sample = gj_eval_traj(problem.traj, t_eval);
open_ref = derive_openloop_reference(c, sample, cfg, param);
ref_plan = make_ref_plan(sample, open_ref, cfg, c);

terminal_idx = find(abs(tspan - t_end) <= 1e-9, 1, 'first');
if isempty(terminal_idx)
    [~, terminal_idx] = min(abs(tspan - t_end));
end

X = zeros(13, n);
U = zeros(12, n);
theta = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
theta_ref = zeros(1, n);
Va_ref = zeros(1, n);
pitch_delta = zeros(1, n);

X(1:3, 1) = [0; 0; 0];
X(4:6, 1) = [0; 0; 0];
X(7:10, 1) = eul2quat([0, deg2rad(c.theta_initial_deg), 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

for k = 1:n
    ref_k = ref_at_k(ref_plan, k, X(:, k), param, cfg.adapter);
    theta_ref(k) = ref_k.theta_d;
    Va_ref(k) = ref_k.Va_d;

    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref_k, param);
    u(1:8) = min(u(1:8), cfg.command.max_main_throttle);
    U(:, k) = u;
    if isfield(dbg.alloc, 'pitch_throttle_delta')
        pitch_delta(k) = dbg.alloc.pitch_throttle_delta;
    end
    [theta(k), alpha(k), gamma(k), Va(k)] = flight_metrics(X(:, k), param);

    if k == n
        break;
    end
    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], X(:, k));
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, max(end - 1, 1));

h = -X(3, :);
x_ref = ref_plan.sample.p(1, :);
h_ref = -ref_plan.sample.p(3, :);
h_err = h - h_ref;
terminal_range = 1:terminal_idx;
main_u = U(1:8, :);
elevon_deg = rad2deg(U(11:12, :));

metrics = struct();
metrics.case_name = string(c.name);
metrics.final_altitude_error_m = h_err(terminal_idx);
metrics.max_abs_altitude_error_m = max(abs(h_err(terminal_range)));
metrics.final_x_error_m = X(1, terminal_idx) - x_ref(terminal_idx);
metrics.max_abs_x_error_m = max(abs(X(1, terminal_range) - x_ref(terminal_range)));
metrics.final_h_m = h(terminal_idx);
metrics.final_h_ref_m = h_ref(terminal_idx);
metrics.final_x_m = X(1, terminal_idx);
metrics.final_x_ref_m = x_ref(terminal_idx);
metrics.final_Va_mps = Va(terminal_idx);
metrics.final_Va_ref_mps = Va_ref(terminal_idx);
metrics.final_theta_deg = rad2deg(theta(terminal_idx));
metrics.final_theta_ref_deg = rad2deg(theta_ref(terminal_idx));
metrics.final_alpha_deg = rad2deg(alpha(terminal_idx));
metrics.final_gamma_deg = rad2deg(gamma(terminal_idx));
metrics.max_abs_theta_error_deg = max(abs(rad2deg(theta(terminal_range) - theta_ref(terminal_range))));
metrics.max_abs_gamma_deg = max(abs(rad2deg(gamma(terminal_range))));
metrics.max_main_throttle = max(main_u(:));
metrics.min_main_throttle = min(main_u(:));
metrics.max_abs_pitch_delta = max(abs(pitch_delta));
metrics.max_abs_elevon_deg = max(abs(elevon_deg(:)));
metrics.throttle_saturation_fraction = mean(main_u(:) >= 0.999 | main_u(:) <= 0.001);
metrics.elevon_saturation_fraction = mean(abs(elevon_deg(:)) >= 30 - 1e-3);
metrics.liftoff_time_s = first_liftoff_time(tspan, h);
metrics.tracking_success = ...
    abs(metrics.final_altitude_error_m) <= cfg.success.final_altitude_error_m ...
    && metrics.max_abs_altitude_error_m <= cfg.success.max_abs_altitude_error_m ...
    && abs(metrics.final_x_error_m) <= cfg.success.final_x_error_m ...
    && metrics.final_Va_mps >= cfg.success.final_Va_min_mps ...
    && metrics.final_theta_deg >= cfg.success.theta_min_deg ...
    && metrics.final_theta_deg <= cfg.success.theta_max_deg ...
    && metrics.max_main_throttle <= cfg.success.max_main_throttle ...
    && metrics.max_abs_elevon_deg <= cfg.success.max_abs_elevon_deg ...
    && metrics.max_abs_theta_error_deg <= cfg.success.max_abs_theta_error_deg;

sim = struct();
sim.t = tspan;
sim.X = X;
sim.U = U;
sim.ref_plan = ref_plan;
sim.h_m = h;
sim.h_ref_m = h_ref;
sim.h_err_m = h_err;
sim.theta_deg = rad2deg(theta);
sim.theta_ref_deg = rad2deg(theta_ref);
sim.alpha_deg = rad2deg(alpha);
sim.alpha_ref_deg = ref_plan.alpha_ref_deg;
sim.gamma_deg = rad2deg(gamma);
sim.gamma_ref_deg = ref_plan.gamma_ref_deg;
sim.Va_mps = Va;
sim.Va_ref_mps = Va_ref;
sim.main_u = main_u;
sim.elevon_deg = elevon_deg;
sim.pitch_delta = pitch_delta;
sim.terminal_idx = terminal_idx;
end

function problem = build_constrained_problem(c, cfg, param)
p0 = [0, 0, 0];
pf = [c.x_f_m, 0, -c.h_f_m];
release = release_accel_boundary(c, cfg, param);

opts = struct();
opts.v0 = [0, 0, 0];
opts.a0 = release.a_start_ned(:).';
opts.j0 = [0, 0, 0];
opts.vf = [c.V_f_mps, 0, 0];
opts.af = [c.a_x_f_mps2, 0, -c.a_h_f_mps2];
opts.jf = [0, 0, 0];
opts.poly_order = 9;
opts.coeff_regularization = 1e-7;
opts.enforce_end_accel = true;

ineq = struct();
ineq.n_check = 120;
ineq.h_f_m = c.h_f_m;
ineq.h_shape_p = c.h_shape_p;
ineq.h_upper_margin = 0.25;
ineq.h_upper_progress_enable = true;
ineq.h_upper_progress_tau = 0.85;
ineq.h_upper_progress_ratio = 0.95;
ineq.h_upper_progress_power = 0.55;
ineq.gamma_max_deg = c.gamma_max_deg;
ineq.x_monotonic = true;
ineq.h_monotonic = true;
ineq.ax_min_initial = 0;
ineq.ax_min_frac = 0.12;
ineq.vx_min_late = 8.0;
ineq.vx_min_late_start_frac = 0.6;
ineq.slack_weight = 1e5;
ineq.slack_pass_tol = 1e-3;

problem = struct();
problem.t_breaks = [0, c.t_total_s];
problem.waypoints = [p0; pf];
problem.release = release;
[problem.traj, problem.exitflag, problem.info] = ...
    gj_solve_min_snap_constrained(p0, pf, c.t_total_s, opts, ineq);
if problem.exitflag <= 0
    error('run_constrained_best_closedloop:QPFailed', ...
        'Constrained QP failed for %s, exitflag=%d.', string(c.name), problem.exitflag);
end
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
release.thrust_accel_mps2 = at;
release.initial_forward_accel_mps2 = ax0;
release.initial_up_accel_mps2 = ah0;
release.a_start_ned = [ax0; 0; -ah0];
end

function ref_plan = make_ref_plan(sample, open_ref, cfg, c)
path_speed = vecnorm(sample.v, 2, 1);
Va_ref = max(path_speed, cfg.success.speed_floor_mps);
Va_ref(end) = max(c.V_f_mps, cfg.success.speed_floor_mps);

ref_plan = struct();
ref_plan.t = sample.t;
ref_plan.sample = sample;
ref_plan.theta_ref_deg = open_ref.theta_ref_deg;
ref_plan.theta_ref_rad = deg2rad(open_ref.theta_ref_deg);
ref_plan.gamma_ref_deg = open_ref.gamma_deg;
ref_plan.gamma_ref_rad = deg2rad(open_ref.gamma_deg);
ref_plan.alpha_ref_deg = open_ref.alpha_ref_deg;
ref_plan.alpha_ref_rad = deg2rad(open_ref.alpha_ref_deg);
ref_plan.Va_ref = Va_ref;
ref_plan.path_speed_mps = path_speed;
ref_plan.path_accel_mps2 = vecnorm(sample.a, 2, 1);
ref_plan.t_end = sample.t(end);
end

function ref = derive_openloop_reference(c, sample, cfg, param)
t = sample.t;
vx = sample.v(1, :);
vz = sample.v(3, :);
ax = sample.a(1, :);
az = sample.a(3, :);
h_dot = -vz;
h_ddot = -az;

path_speed = hypot(vx, h_dot);
gamma = atan2(h_dot, max(vx, 1e-9));
gamma_dot = (vx .* h_ddot - h_dot .* ax) ./ max(path_speed.^2, 0.5^2);

Va_for_aero = max(path_speed, cfg.Va_floor_mps);
lift_specific = max(Va_for_aero .* gamma_dot + param.g * cos(gamma), 0);
qbar = 0.5 * param.rho .* Va_for_aero.^2;
CL_req = param.m .* lift_specific ./ max(qbar * param.S, eps);
alpha_aero = invert_cl_to_alpha(CL_req, cfg, param, c.theta_initial_deg);
theta_aero = rad2deg(gamma) + alpha_aero;

force_x = max(ax, 0.2);
force_h = h_ddot + param.g;
theta_force = rad2deg(atan2(force_h, force_x));
blend = smoothstep((path_speed - 3.0) / 5.0);
theta_ref_deg = (1 - blend) .* theta_force + blend .* theta_aero;
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg = min(max(theta_ref_deg, cfg.theta_min_deg), cfg.theta_max_deg);
theta_ref_deg = smooth_signal(theta_ref_deg, cfg.theta_smooth_window);
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg(end) = min(max(theta_ref_deg(end), cfg.final_theta_min_deg), cfg.final_theta_max_deg);
alpha_ref_deg = theta_ref_deg - rad2deg(gamma);

theta_rad = deg2rad(theta_ref_deg);
theta_rate = gradient(theta_rad, t);

ref = struct();
ref.gamma_deg = rad2deg(gamma);
ref.alpha_ref_deg = alpha_ref_deg;
ref.theta_ref_deg = theta_ref_deg;
ref.theta_rate_degps = rad2deg(theta_rate);
ref.path_speed_mps = path_speed;
end

function ref = ref_at_k(ref_plan, k, x, param, adapter)
[~, ~, ~, Va_now] = flight_metrics(x, param);
ref = struct();
ref.p_d = ref_plan.sample.p(:, k);
ref.v_d = ref_plan.sample.v(:, k);
ref.h_d = -ref_plan.sample.p(3, k);
ref.h_dot_d = -ref_plan.sample.v(3, k);
ref.a_d = ref_plan.sample.a(:, k);
ref.chi_d = 0;
ref.theta_d = ref_plan.theta_ref_rad(k);
ref.alpha_d = ref_plan.alpha_ref_rad(k);
ref.gamma_d = ref_plan.gamma_ref_rad(k);

x_err = ref.p_d(1) - x(1);
vx_err = ref.v_d(1) - x(4);
Va_path_d = ref_plan.Va_ref(k) + adapter.x_gain * x_err ...
    + adapter.vx_gain * vx_err;
ref.Va_d = max(Va_path_d, max(adapter.Va_min_mps, adapter.Va_command_floor_mps));

h = -x(3);
h_dot = -x(6);
h_err = ref.h_d - h;
h_dot_err = ref.h_dot_d - h_dot;
speed_err = ref.Va_d - Va_now;
t = ref_plan.t(k);
ax_ref = ref_plan.sample.a(1, k);
ah_ref = -ref_plan.sample.a(3, k);

initial_boost = adapter.boost_amp * exp(-t / max(adapter.boost_tau_s, eps));
throttle_d = adapter.throttle_base ...
    + adapter.h_gain * h_err ...
    + adapter.h_dot_gain * h_dot_err ...
    + adapter.Va_gain * speed_err ...
    + adapter.x_throttle_gain * x_err ...
    + adapter.vx_throttle_gain * vx_err ...
    + adapter.ax_ff_gain * max(0, ax_ref) ...
    + adapter.ah_ff_gain * max(0, ah_ref) ...
    + initial_boost;
ref.throttle_d = min(max(throttle_d, param.fw_throttle_min), adapter.max_main_throttle);
end

function plot_tracking_result(c, sim, metrics, fig_dir)
ref = sim.ref_plan;
x_ref = ref.sample.p(1, :);
h_ref = -ref.sample.p(3, :);
x = sim.X(1, :);
h = sim.h_m;

fig = figure('Color', 'w', 'Position', [80, 80, 1280, 760]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x_ref, h_ref, 'b--', 'LineWidth', 2); hold on;
plot(x, h, 'r-', 'LineWidth', 1.8); grid on;
xlabel('x / m'); ylabel('h / m'); title('path tracking');
legend('planned', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, h_ref, 'b--', sim.t, h, 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('h / m'); title('altitude tracking');
legend('ref', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, sim.h_err_m, 'k-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('h error / m'); title('altitude error');

nexttile;
plot(sim.t, sim.Va_ref_mps, 'b--', sim.t, sim.Va_mps, 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('V_a / m/s'); title('airspeed');
legend('ref', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, sim.theta_ref_deg, 'b--', sim.t, sim.theta_deg, 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('\theta / deg'); title('pitch tracking');
legend('ref', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, sim.alpha_ref_deg, 'b--', sim.t, sim.alpha_deg, 'r-', 'LineWidth', 1.5); hold on;
plot(sim.t, sim.gamma_ref_deg, 'c--', sim.t, sim.gamma_deg, 'm-', 'LineWidth', 1.2);
grid on; xlabel('t / s'); ylabel('deg'); title('alpha and gamma');
legend('\alpha ref', '\alpha', '\gamma ref', '\gamma', 'Location', 'best');

sgtitle(sprintf('%s: h err %.2f m, x err %.2f m, success %d', ...
    string(c.name), metrics.final_altitude_error_m, metrics.final_x_error_m, ...
    metrics.tracking_success));
exportgraphics(fig, fullfile(fig_dir, 'constrained_best_tracking_result.png'), 'Resolution', 180);
end

function plot_actuators(~, sim, metrics, fig_dir)
fig = figure('Color', 'w', 'Position', [80, 80, 1280, 700]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(sim.t, sim.main_u', 'LineWidth', 1.0); grid on;
xlabel('t / s'); ylabel('main throttle'); title('main throttles');
ylim([0, 1.05]);

nexttile;
plot(sim.t, mean(sim.main_u(1:4, :), 1), 'b-', 'LineWidth', 1.6); hold on;
plot(sim.t, mean(sim.main_u(5:8, :), 1), 'r-', 'LineWidth', 1.6); grid on;
xlabel('t / s'); ylabel('throttle'); title('front/rear throttle');
legend('front mean', 'rear mean', 'Location', 'best');
ylim([0, 1.05]);

nexttile;
plot(sim.t, sim.elevon_deg(1, :), 'b-', sim.t, sim.elevon_deg(2, :), 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('elevon / deg'); title('elevons');
legend('left', 'right', 'Location', 'best');

nexttile;
plot(sim.t, sim.pitch_delta, 'k-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('pitch throttle delta'); title('front/rear differential');

sgtitle(sprintf('Actuators: max throttle %.2f, max elevon %.1f deg, pitch delta %.2f', ...
    metrics.max_main_throttle, metrics.max_abs_elevon_deg, metrics.max_abs_pitch_delta));
exportgraphics(fig, fullfile(fig_dir, 'constrained_best_actuators.png'), 'Resolution', 180);
end

function [theta, alpha, gamma, Va] = flight_metrics(x, param)
q_eb = x(7:10) / norm(x(7:10));
eul = quat2eul(q_eb', 'ZYX');
theta = eul(2);
R_eb = quat2rotm(q_eb');
R_be = R_eb';
Va_b = R_be * (x(4:6) - param.wind(:));
Va = norm(Va_b);
alpha = atan2(Va_b(3), Va_b(1));
vh = hypot(x(4), x(5));
gamma = atan2(-x(6), max(vh, 1e-9));
end

function t_liftoff = first_liftoff_time(tspan, h)
idx = find(h > 0.2, 1, 'first');
if isempty(idx)
    t_liftoff = NaN;
else
    t_liftoff = tspan(idx);
end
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

function y = smooth_signal(x, window)
window = max(1, round(window));
if window <= 1 || numel(x) < 3
    y = x;
    return;
end
kernel = ones(1, window) / window;
y = conv(x, kernel, 'same');
edge = floor(window / 2);
if edge > 0
    y(1:edge) = x(1:edge);
    y(end - edge + 1:end) = x(end - edge + 1:end);
end
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x .* x .* (3 - 2 .* x);
end
