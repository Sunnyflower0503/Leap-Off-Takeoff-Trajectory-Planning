%% test_takeoff_high_aoa_fw_closedloop.m
% Closed-loop check: high-AoA jump-takeoff reference through FW controller
% and the copied GJ 6DOF model.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

out_dir = fullfile(gj_dir, 'results', 'takeoff_high_aoa', 'closedloop_fw');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

alpha_initial_deg = 45;
opts = struct();
opts.height_initial_m = 0.0;
opts.height_final_m = 10.0;
opts.Va_final_mps = 10.0;
opts.alpha_final_deg = 5.0;
opts.theta_initial_deg = 45.0;
opts.t_total = 12.0;
opts.range_m = 65.0;
opts.jump_fraction = 0.54;
opts.jump_distance_m = 35.0;
opts.ground_roll_fraction = 0.0;

problem = gj_takeoff_problem(alpha_initial_deg, opts);

param = init_param_zx_fw_ctrl();
param.ground.enable = true;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.24;
param.fw_pitch_max = 70 * param.D2R;
param.fw_pitch_min = -10 * param.D2R;
param.fw_gamma_max = 30 * param.D2R;
param.moment_max = [2.4; 3.2; 0.0];
param.K_theta = diag([8.0, 9.0, 0.2]);
param.K_omega_p = diag([10.0, 12.0, 0.2]);

dt = param.ctrl_dt;
t_end_sim = problem.t_breaks(end) + 5.0;
tspan = problem.t_breaks(1):dt:t_end_sim;
n = numel(tspan);
ref_plan = gj_make_ref_schedule(problem, tspan);
ref_plan.Va_ref = max(ref_plan.Va_ref, 4.0);
adapter = struct();
adapter.use_throttle_adapter = true;
adapter.Va_min_mps = 4.0;
adapter.throttle_base = 0.46;
adapter.h_gain = 0.040;
adapter.h_dot_gain = 0.12;
adapter.Va_gain = 0.025;
adapter.boost_amp = 0.30;
adapter.boost_tau_s = 1.6;

X = zeros(13, n);
U = zeros(12, n);
theta = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
theta_cmd = zeros(1, n);
dt_main = zeros(1, n);
pitch_delta = zeros(1, n);
h_ref = zeros(1, n);
Va_ref = zeros(1, n);
theta_ref = zeros(1, n);
alpha_ref = zeros(1, n);

X(1:3, 1) = [0; 0; -opts.height_initial_m];
X(4:6, 1) = [0; 0; 0];
X(7:10, 1) = eul2quat([0, deg2rad(problem.theta_initial_deg), 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

fprintf('===== GJ high-AoA takeoff FW closed-loop check =====\n');
fprintf('Task: no-ground-roll jump, alpha/theta %.1f deg -> h %.1f m, Va %.1f m/s\n', ...
    problem.alpha_initial_deg, problem.height_final_m, problem.Va_final_mps);

for k = 1:n
    ref_k = gj_takeoff_ref_adapter(ref_plan, k, X(:, k), param, adapter);
    h_ref(k) = ref_k.h_d;
    Va_ref(k) = ref_k.Va_d;
    theta_ref(k) = ref_k.theta_d;
    alpha_ref(k) = ref_plan.alpha_ref_rad(k);

    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref_k, param);
    U(:, k) = u;
    theta_cmd(k) = dbg.theta_cmd;
    dt_main(k) = dbg.dt_main;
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

assert(all(isfinite(X(:))), 'State became non-finite.');
assert(all(isfinite(U(:))), 'Command became non-finite.');

h = -X(3, :);
p_ref = ref_plan.sample.p;
h_ref_plan = -p_ref(3, :);
pos_err = vecnorm(X(1:3, :) - p_ref, 2, 1);
h_err = h - h_ref_plan;
main_u = U(1:8, :);
elevon_deg = rad2deg(U(11:12, :));

metrics = struct();
metrics.final_altitude_m = h(end);
metrics.final_altitude_ref_m = h_ref_plan(end);
metrics.final_altitude_error_m = h_err(end);
metrics.final_x_m = X(1, end);
metrics.final_x_ref_m = p_ref(1, end);
metrics.final_x_error_m = X(1, end) - p_ref(1, end);
metrics.final_Va_mps = Va(end);
metrics.final_Va_ref_mps = Va_ref(end);
metrics.final_theta_deg = rad2deg(theta(end));
metrics.final_theta_ref_deg = rad2deg(theta_ref(end));
metrics.final_alpha_deg = rad2deg(alpha(end));
metrics.final_alpha_ref_deg = rad2deg(alpha_ref(end));
metrics.final_gamma_deg = rad2deg(gamma(end));
metrics.max_altitude_m = max(h);
metrics.min_altitude_m = min(h);
metrics.max_abs_altitude_error_m = max(abs(h_err));
metrics.rms_altitude_error_m = rms(h_err);
metrics.max_position_error_m = max(pos_err);
metrics.max_Va_mps = max(Va);
metrics.min_Va_mps = min(Va);
metrics.max_abs_theta_error_deg = max(abs(rad2deg(theta - theta_ref)));
metrics.max_abs_alpha_error_deg = max(abs(rad2deg(alpha - alpha_ref)));
metrics.max_abs_gamma_deg = max(abs(rad2deg(gamma)));
metrics.max_main_throttle = max(main_u(:));
metrics.min_main_throttle = min(main_u(:));
metrics.max_abs_pitch_delta = max(abs(pitch_delta));
metrics.max_abs_elevon_deg = max(abs(elevon_deg(:)));
metrics.throttle_saturation_fraction = mean(main_u(:) >= 0.999 | main_u(:) <= 0.001);
metrics.elevon_saturation_fraction = mean(abs(elevon_deg(:)) >= rad2deg(param.delta_ae_lim(2)) - 1e-3);
metrics.liftoff_time_s = first_liftoff_time(tspan, h);

fprintf('Final altitude/ref/error: %.3f / %.3f / %.3f m\n', ...
    metrics.final_altitude_m, metrics.final_altitude_ref_m, metrics.final_altitude_error_m);
fprintf('Final x/ref/error: %.3f / %.3f / %.3f m\n', ...
    metrics.final_x_m, metrics.final_x_ref_m, metrics.final_x_error_m);
fprintf('Final Va/ref: %.3f / %.3f m/s\n', metrics.final_Va_mps, metrics.final_Va_ref_mps);
fprintf('Final theta/ref: %.3f / %.3f deg\n', ...
    metrics.final_theta_deg, metrics.final_theta_ref_deg);
fprintf('Final alpha/ref: %.3f / %.3f deg\n', ...
    metrics.final_alpha_deg, metrics.final_alpha_ref_deg);
fprintf('Max altitude error: %.3f m, max position error: %.3f m\n', ...
    metrics.max_abs_altitude_error_m, metrics.max_position_error_m);
fprintf('Main throttle range: [%.3f, %.3f], saturation fraction: %.3f\n', ...
    metrics.min_main_throttle, metrics.max_main_throttle, metrics.throttle_saturation_fraction);
fprintf('Max pitch throttle delta: %.3f, max abs elevon: %.3f deg\n', ...
    metrics.max_abs_pitch_delta, metrics.max_abs_elevon_deg);
fprintf('Liftoff time h>0.2m: %.3f s\n', metrics.liftoff_time_s);

save(fullfile(out_dir, 'takeoff_high_aoa_fw_closedloop_log.mat'), ...
    'problem', 'ref_plan', 'tspan', 'X', 'U', 'theta', 'alpha', 'gamma', 'Va', ...
    'theta_cmd', 'dt_main', 'pitch_delta', 'theta_ref', 'alpha_ref', ...
    'h_ref', 'Va_ref', 'metrics', 'param', 'adapter');
writetable(struct2table(metrics), fullfile(out_dir, 'takeoff_high_aoa_fw_closedloop_metrics.csv'));

plot_closedloop(problem, ref_plan, tspan, X, U, h, Va, theta, theta_ref, ...
    alpha, alpha_ref, gamma, pitch_delta, h_ref_plan);
out_png = fullfile(out_dir, 'takeoff_high_aoa_fw_closedloop_summary.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);
fprintf('===== High-AoA takeoff FW closed-loop check complete =====\n');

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

function plot_closedloop(problem, ref_plan, tspan, X, U, h, Va, theta, theta_ref, ...
    alpha, alpha_ref, gamma, pitch_delta, h_ref_plan)
figure('Color', 'w', 'Position', [80 60 1350 1050]);

subplot(5, 1, 1);
plot(ref_plan.sample.p(1, :), h_ref_plan, '--', 'LineWidth', 1.2); hold on;
plot(X(1, :), h, 'LineWidth', 1.3);
grid on; ylabel('Altitude [m]');
title(sprintf('FW closed-loop high-AoA jump takeoff, alpha initial %.0f deg', ...
    problem.alpha_initial_deg));
legend('planner', 'model', 'Location', 'best');

subplot(5, 1, 2);
plot(tspan, h, 'LineWidth', 1.3); hold on;
plot(tspan, h_ref_plan, '--', 'LineWidth', 1.1);
grid on; ylabel('h [m]');
legend('h', 'h ref', 'Location', 'best');

subplot(5, 1, 3);
plot(tspan, rad2deg(theta), 'LineWidth', 1.3); hold on;
plot(tspan, rad2deg(theta_ref), '--', 'LineWidth', 1.1);
plot(tspan, rad2deg(alpha), 'LineWidth', 1.3);
plot(tspan, rad2deg(alpha_ref), '--', 'LineWidth', 1.1);
plot(tspan, rad2deg(gamma), 'LineWidth', 1.0);
grid on; ylabel('Angle [deg]');
legend('\theta', '\theta ref', '\alpha', '\alpha ref', '\gamma', 'Location', 'best');

subplot(5, 1, 4);
plot(tspan, Va, 'LineWidth', 1.3); hold on;
plot(tspan, ref_plan.Va_ref, '--', 'LineWidth', 1.1);
grid on; ylabel('Va [m/s]');
legend('Va', 'Va ref', 'Location', 'best');

subplot(5, 1, 5);
plot(tspan, mean(U(1:4, :), 1), 'LineWidth', 1.2); hold on;
plot(tspan, mean(U(5:8, :), 1), 'LineWidth', 1.2);
plot(tspan, pitch_delta, 'LineWidth', 1.2);
plot(tspan, rad2deg(U(11:12, :))', 'LineWidth', 1.0);
grid on; xlabel('Time [s]');
ylabel('Cmd');
legend('front throttle mean', 'rear throttle mean', 'pitch throttle delta', ...
    '\delta_{aeL} [deg]', '\delta_{aeR} [deg]', 'Location', 'best');
end
