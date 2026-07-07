%% run_realtime_replan_closedloop.m
% Pseudo-realtime receding-horizon minimum-snap takeoff simulation.
%
% Every replan interval, rebuild a constrained minimum-snap trajectory from
% the current 6DOF aircraft state to the terminal transition state. The
% controller receives only the newest first-step command.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear zx_fw_controller fw_attitude_control_law;

out_dir = fullfile(gj_dir, 'results', 'takeoff_realtime_replan');
fig_dir = fullfile(out_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

cfg = realtime_config();
param = init_closedloop_param();
target = cfg.plan.target;

fprintf('===== Realtime constrained minimum-snap replanning =====\n');
fprintf('Target: x %.1f m, h %.1f m, Vf %.1f m/s, T %.2f s\n', ...
    target.x_f_m, target.h_f_m, target.V_f_mps, cfg.plan.total_time_s);
fprintf('Replan interval: %.2f s\n', cfg.replan_interval_s);

[sim, metrics] = run_realtime_case(cfg, param);
metrics_table = struct2table(metrics);
writetable(metrics_table, fullfile(out_dir, 'realtime_replan_metrics.csv'));
save(fullfile(out_dir, 'realtime_replan_log.mat'), 'cfg', 'param', 'sim', 'metrics');

plot_realtime_tracking(sim, metrics, fig_dir);
plot_realtime_actuators(sim, metrics, fig_dir);

disp(metrics_table);
fprintf('Saved: %s\n', fullfile(out_dir, 'realtime_replan_metrics.csv'));
fprintf('Saved figures to: %s\n', fig_dir);
fprintf('===== Realtime replanning simulation complete =====\n');

function cfg = realtime_config()
cfg = struct();
cfg.plan = gj_takeoff_constraint_template();
cfg.replan_interval_s = 0.20;
cfg.sim_extra_s = 1.0;
cfg.release.thrust_accel_mps2 = 22.0;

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

cfg.success.final_altitude_error_m = 2.5;
cfg.success.max_abs_altitude_error_m = 4.0;
cfg.success.final_x_error_m = 10.0;
cfg.success.final_Va_min_mps = 8.0;
cfg.success.max_main_throttle = 1.001;
cfg.success.max_abs_elevon_deg = 30.0;
cfg.success.max_abs_theta_error_deg = 45.0;
cfg.success.theta_min_deg = -6.0;
cfg.success.theta_max_deg = 45.0;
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

function [sim, metrics] = run_realtime_case(cfg, param)
t_final = cfg.plan.total_time_s;
tspan = 0:param.ctrl_dt:(t_final + cfg.sim_extra_s);
n = numel(tspan);
terminal_idx = find(tspan >= t_final - 1e-9, 1, 'first');

X = zeros(13, n);
U = zeros(12, n);
theta = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
theta_ref = nan(1, n);
Va_ref = nan(1, n);
gamma_ref = nan(1, n);
alpha_ref = nan(1, n);
pitch_delta = zeros(1, n);
qp_exitflag = nan(1, n);
qp_max_slack = nan(1, n);
qp_total_time_s = nan(1, n);
qp_build_time_s = nan(1, n);
qp_solve_time_s = nan(1, n);
qp_ref_time_s = nan(1, n);
replan_id = zeros(1, n);

X(1:3, 1) = [0; 0; 0];
X(4:6, 1) = [0; 0; 0];
X(7:10, 1) = eul2quat([0, deg2rad(cfg.plan.theta_initial_deg), 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

active_ref = [];
active_info = [];
plan_cfg = cfg.plan;
next_replan_t = 0;
replan_count = 0;

warmup_realtime_planner(tspan, X, theta(1), cfg, param);

for k = 1:n
    [theta(k), alpha(k), gamma(k), Va(k)] = flight_metrics(X(:, k), param);

    if tspan(k) >= next_replan_t - 1e-9 || isempty(active_ref)
        state_now = state_from_sim(tspan, X, k, theta(k), cfg, param);
        if replan_count == 0
            plan_cfg.qp_algorithm = 'interior-point-convex';
            if isfield(plan_cfg, 'x0')
                plan_cfg = rmfield(plan_cfg, 'x0');
            end
        else
            plan_cfg.qp_algorithm = cfg.plan.qp_algorithm;
        end
        [~, active_ref, active_info] = gj_replan_takeoff_min_snap( ...
            state_now, plan_cfg.target, plan_cfg, param);
        if isfield(active_info, 'solution') && all(isfinite(active_info.solution))
            plan_cfg.x0 = active_info.solution;
        end
        qp_total_time_s(k) = active_info.total_time_s;
        qp_build_time_s(k) = active_info.build_time_s;
        qp_solve_time_s(k) = active_info.solve_time_s;
        qp_ref_time_s(k) = active_info.ref_time_s;
        replan_count = replan_count + 1;
        next_replan_t = tspan(k) + cfg.replan_interval_s;
    end

    ref_k = controller_ref(active_ref, X(:, k), tspan(k), Va(k), cfg, param);
    theta_ref(k) = ref_k.theta_d;
    Va_ref(k) = ref_k.Va_d;
    gamma_ref(k) = ref_k.gamma_d;
    alpha_ref(k) = ref_k.alpha_d;
    qp_exitflag(k) = active_info.exitflag;
    qp_max_slack(k) = active_info.max_slack;
    replan_id(k) = replan_count;

    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref_k, param);
    U(:, k) = u;
    if isfield(dbg.alloc, 'pitch_throttle_delta')
        pitch_delta(k) = dbg.alloc.pitch_throttle_delta;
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

h = -X(3, :);
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
terminal_range = 1:terminal_idx;
main_u = U(1:8, :);
elevon_deg = rad2deg(U(11:12, :));

metrics = struct();
metrics.final_altitude_error_m = h(terminal_idx) - h_target;
metrics.max_abs_altitude_error_m = max(abs(h(terminal_range) - h_target));
metrics.final_x_error_m = X(1, terminal_idx) - x_target;
metrics.max_abs_x_error_m = max(abs(X(1, terminal_range) - x_target));
metrics.final_h_m = h(terminal_idx);
metrics.final_h_ref_m = h_target;
metrics.final_x_m = X(1, terminal_idx);
metrics.final_x_ref_m = x_target;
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
metrics.replan_count = replan_count;
metrics.max_qp_slack = max(qp_max_slack, [], 'omitnan');
metrics.mean_qp_total_time_s = mean(qp_total_time_s, 'omitnan');
metrics.max_qp_total_time_s = max(qp_total_time_s, [], 'omitnan');
metrics.mean_qp_build_time_s = mean(qp_build_time_s, 'omitnan');
metrics.mean_qp_solve_time_s = mean(qp_solve_time_s, 'omitnan');
metrics.mean_qp_ref_time_s = mean(qp_ref_time_s, 'omitnan');
metrics.max_qp_solve_time_s = max(qp_solve_time_s, [], 'omitnan');
metrics.tracking_success = ...
    abs(metrics.final_altitude_error_m) <= cfg.success.final_altitude_error_m ...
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
sim.h_m = h;
sim.x_target_m = x_target;
sim.h_target_m = h_target;
sim.theta_deg = rad2deg(theta);
sim.theta_ref_deg = rad2deg(theta_ref);
sim.alpha_deg = rad2deg(alpha);
sim.alpha_ref_deg = rad2deg(alpha_ref);
sim.gamma_deg = rad2deg(gamma);
sim.gamma_ref_deg = rad2deg(gamma_ref);
sim.Va_mps = Va;
sim.Va_ref_mps = Va_ref;
sim.main_u = main_u;
sim.elevon_deg = elevon_deg;
sim.pitch_delta = pitch_delta;
sim.qp_exitflag = qp_exitflag;
sim.qp_max_slack = qp_max_slack;
sim.qp_total_time_s = qp_total_time_s;
sim.qp_build_time_s = qp_build_time_s;
sim.qp_solve_time_s = qp_solve_time_s;
sim.qp_ref_time_s = qp_ref_time_s;
sim.replan_id = replan_id;
sim.terminal_idx = terminal_idx;
end

function warmup_realtime_planner(tspan, X, theta0, cfg, param)
warm_times = [0, 0.2, 0.4, 0.6, 0.8, 2.0, 4.0];
for i = 1:numel(warm_times)
    warm_tspan = tspan;
    warm_tspan(1) = warm_times(i);
    state_now = state_from_sim(warm_tspan, X, 1, theta0, cfg, param);
    state_now.t = warm_times(i);
    gj_replan_takeoff_min_snap(state_now, cfg.plan.target, cfg.plan, param);
end
end

function state_now = state_from_sim(tspan, X, k, theta, cfg, param)
if k > 1
    dt = max(tspan(k) - tspan(k - 1), eps);
    a_ned = (X(4:6, k) - X(4:6, k - 1)) / dt;
else
    theta0 = deg2rad(cfg.plan.theta_initial_deg);
    ax0 = cfg.release.thrust_accel_mps2 * cos(theta0);
    ah0 = cfg.release.thrust_accel_mps2 * sin(theta0) - param.g;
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
ref.throttle_d = min(max(throttle_d, param.fw_throttle_min), param.fw_throttle_max);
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
plot(sim.t, sim.theta_ref_deg, 'b--', sim.t, sim.theta_deg, 'r-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('\theta / deg'); title('pitch command');
legend('cmd', 'actual', 'Location', 'best');

nexttile;
plot(sim.t, sim.qp_max_slack, 'k.', 'MarkerSize', 9); grid on;
xlabel('t / s'); ylabel('QP max slack'); title('replan slack');

sgtitle(sprintf('Realtime replanning: h err %.2f m, x err %.2f m, success %d', ...
    metrics.final_altitude_error_m, metrics.final_x_error_m, metrics.tracking_success));
exportgraphics(fig, fullfile(fig_dir, 'realtime_replan_tracking.png'), 'Resolution', 180);
end

function plot_realtime_actuators(sim, metrics, fig_dir)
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
plot(sim.t, sim.qp_total_time_s, 'k.', 'MarkerSize', 9); hold on;
plot(sim.t, sim.qp_solve_time_s, 'r.', 'MarkerSize', 8); grid on;
xlabel('t / s'); ylabel('time / s'); title('QP timing');
legend('total', 'solve', 'Location', 'best');

sgtitle(sprintf('Actuators: max throttle %.2f, max elevon %.1f deg', ...
    metrics.max_main_throttle, metrics.max_abs_elevon_deg));
exportgraphics(fig, fullfile(fig_dir, 'realtime_replan_actuators.png'), 'Resolution', 180);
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
