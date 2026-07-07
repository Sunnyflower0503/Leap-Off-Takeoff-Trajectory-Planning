%% test_high_aoa_level_flight_throttle_pitch.m
% High-AoA fixed-wing level-flight smoke test for GJ.
%
% This test commands theta_d directly and lets the GJ FW allocation use
% front/rear throttle differential to assist pitch moment.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

out_dir = fullfile(gj_dir, 'results', 'high_aoa_level_flight');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

param = init_param_zx_fw_ctrl();
param.ground.enable = false;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.22;
param.fw_pitch_max = 40 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.moment_max = [2.2; 3.0; 0.0];
param.K_theta = diag([8.0, 9.0, 0.2]);
param.K_omega_p = diag([10.0, 12.0, 0.2]);

theta_ref = 30 * param.D2R;
Va_ref = 12.0;
h_ref = 30.0;
dt = param.ctrl_dt;
t_end = 6.0;
tspan = 0:dt:t_end;
n = numel(tspan);

ref = struct();
ref.Va_d = Va_ref;
ref.h_d = h_ref;
ref.h_dot_d = 0;
ref.chi_d = 0;
ref.theta_d = theta_ref;
ref.phase_id = 1;

X = zeros(13, n);
U = zeros(12, n);
theta_cmd = zeros(1, n);
theta = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
pitch_delta = zeros(1, n);

X(1:3, 1) = [0; 0; -h_ref];
X(4:6, 1) = [Va_ref; 0; 0];
X(7:10, 1) = eul2quat([0, theta_ref, 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

fprintf('===== GJ high-AoA FW level-flight smoke =====\n');
fprintf('theta_ref: %.1f deg, Va_ref: %.1f m/s\n', rad2deg(theta_ref), Va_ref);

for k = 1:n
    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref, param);
    U(:, k) = u;
    theta_cmd(k) = dbg.theta_cmd;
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
metrics = struct();
metrics.final_altitude_m = h(end);
metrics.final_theta_deg = rad2deg(theta(end));
metrics.final_alpha_deg = rad2deg(alpha(end));
metrics.final_gamma_deg = rad2deg(gamma(end));
metrics.final_Va_mps = Va(end);
metrics.max_abs_altitude_error_m = max(abs(h - h_ref));
main_u = U(1:8, :);
elevon_deg = rad2deg(U(11:12, :));
metrics.max_main_throttle = max(main_u(:));
metrics.min_main_throttle = min(main_u(:));
metrics.max_abs_pitch_delta = max(abs(pitch_delta));
metrics.max_abs_elevon_deg = max(abs(elevon_deg(:)));

fprintf('Final altitude: %.3f m\n', metrics.final_altitude_m);
fprintf('Final theta:    %.3f deg\n', metrics.final_theta_deg);
fprintf('Final alpha:    %.3f deg\n', metrics.final_alpha_deg);
fprintf('Final gamma:    %.3f deg\n', metrics.final_gamma_deg);
fprintf('Final Va:       %.3f m/s\n', metrics.final_Va_mps);
fprintf('Max altitude error: %.3f m\n', metrics.max_abs_altitude_error_m);
fprintf('Main throttle range: [%.3f, %.3f]\n', ...
    metrics.min_main_throttle, metrics.max_main_throttle);
fprintf('Max pitch throttle delta: %.3f\n', metrics.max_abs_pitch_delta);
fprintf('Max abs elevon: %.3f deg\n', metrics.max_abs_elevon_deg);

save(fullfile(out_dir, 'high_aoa_level_flight_log.mat'), ...
    'tspan', 'X', 'U', 'theta', 'theta_cmd', 'alpha', 'gamma', 'Va', ...
    'pitch_delta', 'ref', 'param', 'metrics');

metric_table = struct2table(metrics);
writetable(metric_table, fullfile(out_dir, 'high_aoa_level_flight_metrics.csv'));

plot_results(tspan, X, U, theta, theta_cmd, alpha, gamma, Va, pitch_delta, h_ref);
out_png = fullfile(out_dir, 'high_aoa_level_flight_summary.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);
fprintf('===== High-AoA FW level-flight smoke complete =====\n');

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

function plot_results(tspan, X, U, theta, theta_cmd, alpha, gamma, Va, pitch_delta, h_ref)
h = -X(3, :);
figure('Color', 'w', 'Position', [80 60 1300 950]);

subplot(4, 1, 1);
plot(tspan, h, 'LineWidth', 1.3); hold on;
yline(h_ref, '--');
grid on; ylabel('Altitude [m]');
title('GJ high-AoA fixed-wing level-flight smoke');
legend('h', 'h ref', 'Location', 'best');

subplot(4, 1, 2);
plot(tspan, rad2deg(theta), 'LineWidth', 1.3); hold on;
plot(tspan, rad2deg(theta_cmd), '--', 'LineWidth', 1.1);
plot(tspan, rad2deg(alpha), 'LineWidth', 1.3);
plot(tspan, rad2deg(gamma), 'LineWidth', 1.3);
grid on; ylabel('Angle [deg]');
legend('\theta', '\theta cmd', '\alpha', '\gamma', 'Location', 'best');

subplot(4, 1, 3);
plot(tspan, Va, 'LineWidth', 1.3);
grid on; ylabel('Va [m/s]');

subplot(4, 1, 4);
plot(tspan, mean(U(1:4, :), 1), 'LineWidth', 1.3); hold on;
plot(tspan, mean(U(5:8, :), 1), 'LineWidth', 1.3);
plot(tspan, pitch_delta, 'LineWidth', 1.3);
plot(tspan, rad2deg(U(11:12, :))', 'LineWidth', 1.1);
grid on; xlabel('Time [s]');
ylabel('Throttle / elevon');
legend('front throttle mean', 'rear throttle mean', 'pitch throttle delta', ...
    '\delta_{aeL} [deg]', '\delta_{aeR} [deg]', 'Location', 'best');
end
