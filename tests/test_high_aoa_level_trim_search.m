%% test_high_aoa_level_trim_search.m
% Search fixed-wing high-AoA level-flight trim points using the GJ model.
%
% The search uses front/rear main throttle groups and symmetric elevons:
%   u(1:4)  = front throttle
%   u(5:8)  = rear throttle
%   u(11:12)= common elevon

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

out_dir = fullfile(gj_dir, 'results', 'high_aoa_level_trim');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

param = init_param_zx_fw_ctrl();
param.ground.enable = false;
param.prop_angle = zeros(8, 1);

alpha_targets_deg = 5:5:60;
Va_grid = 4:1:16;

rows = [];
best_rows = [];
fprintf('===== GJ high-AoA level-flight trim search =====\n');

for alpha_deg = alpha_targets_deg
    alpha = deg2rad(alpha_deg);
    best = [];
    best_cost = inf;
    for Va = Va_grid
        x = make_level_state(Va, alpha);
        z0 = [param.fw_throttle_trim; param.fw_throttle_trim; param.fw_delta_ae_trim];
        obj = @(z) trim_cost(z, x, param);
        opts = optimset('Display', 'off', 'MaxIter', 500, 'MaxFunEvals', 2000, ...
            'TolX', 1e-6, 'TolFun', 1e-8);
        [z_opt, cost] = fminsearch(obj, z0, opts);
        [cost, metrics] = trim_cost(z_opt, x, param);
        rec = [alpha_deg, Va, cost, metrics.dt_front, metrics.dt_rear, ...
            rad2deg(metrics.de), metrics.ax, metrics.az, metrics.qdot, ...
            metrics.max_abs_domega, metrics.max_abs_accel];
        rows = [rows; rec]; %#ok<AGROW>
        if cost < best_cost
            best_cost = cost;
            best = rec;
        end
    end
    best_rows = [best_rows; best]; %#ok<AGROW>
    fprintf('alpha %5.1f deg best: Va %.1f m/s, cost %.4g, front %.3f, rear %.3f, de %.2f deg, ax %.3f, az %.3f, qdot %.3f\n', ...
        best(1), best(2), best(3), best(4), best(5), best(6), best(7), best(8), best(9));
end

names = {'alpha_deg', 'Va_mps', 'cost', 'dt_front', 'dt_rear', ...
    'de_deg', 'ax_mps2', 'az_mps2', 'qdot_radps2', ...
    'max_abs_domega_radps2', 'max_abs_accel_mps2'};
all_tbl = array2table(rows, 'VariableNames', names);
best_tbl = array2table(best_rows, 'VariableNames', names);
writetable(all_tbl, fullfile(out_dir, 'high_aoa_level_trim_all.csv'));
writetable(best_tbl, fullfile(out_dir, 'high_aoa_level_trim_best.csv'));

plot_trim_results(all_tbl, best_tbl);
out_png = fullfile(out_dir, 'high_aoa_level_trim_summary.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);

plot_full_alpha_coefficients(param, alpha_targets_deg);
coeff_png = fullfile(out_dir, 'high_aoa_cl_cd.png');
print(gcf, coeff_png, '-dpng', '-r180');
fprintf('Saved: %s\n', coeff_png);
fprintf('===== Trim search complete =====\n');

function x = make_level_state(Va, alpha)
theta = alpha;
x = zeros(13, 1);
x(1:3) = [0; 0; -30];
x(4:6) = [Va; 0; 0];
x(7:10) = eul2quat([0, theta, 0], 'ZYX')';
x(11:13) = [0; 0; 0];
end

function [cost, metrics] = trim_cost(z, x, param)
dt_front = sat(z(1), param.fw_throttle_min, param.fw_throttle_max);
dt_rear = sat(z(2), param.fw_throttle_min, param.fw_throttle_max);
de = sat(z(3), param.delta_ae_lim(1), param.delta_ae_lim(2));

u = zeros(12, 1);
u(1:4) = dt_front;
u(5:8) = dt_rear;
u(11:12) = de;

dx = tandem_zx_dynamics(0, x, u, param);
accel = dx(4:6);
domega = dx(11:13);

% Level trim prioritizes zero horizontal/vertical acceleration and pitch
% angular acceleration; roll/yaw residuals are still penalized.
r = [ ...
    accel(1) / 2.0; ...
    accel(3) / 2.0; ...
    domega(2) * 2.0; ...
    accel(2) / 2.0; ...
    domega(1); ...
    domega(3)];

sat_penalty = 0;
sat_penalty = sat_penalty + 10 * max(0, abs(z(1) - dt_front));
sat_penalty = sat_penalty + 10 * max(0, abs(z(2) - dt_rear));
sat_penalty = sat_penalty + 2 * max(0, abs(z(3) - de));

cost = r' * r + sat_penalty;

metrics = struct();
metrics.dt_front = dt_front;
metrics.dt_rear = dt_rear;
metrics.de = de;
metrics.ax = accel(1);
metrics.az = accel(3);
metrics.qdot = domega(2);
metrics.max_abs_domega = max(abs(domega));
metrics.max_abs_accel = max(abs(accel));
end

function plot_trim_results(all_tbl, best_tbl)
figure('Color', 'w', 'Position', [90 70 1250 900]);

subplot(3, 2, 1);
semilogy(best_tbl.alpha_deg, best_tbl.cost, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('best cost');
title('Best trim cost');

subplot(3, 2, 2);
plot(best_tbl.alpha_deg, best_tbl.Va_mps, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('best Va [m/s]');
title('Best speed');

subplot(3, 2, 3);
plot(best_tbl.alpha_deg, best_tbl.dt_front, '-o', 'LineWidth', 1.3); hold on;
plot(best_tbl.alpha_deg, best_tbl.dt_rear, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('throttle');
legend('front', 'rear', 'Location', 'best');

subplot(3, 2, 4);
plot(best_tbl.alpha_deg, best_tbl.de_deg, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('common elevon [deg]');

subplot(3, 2, 5);
plot(best_tbl.alpha_deg, best_tbl.ax_mps2, '-o', 'LineWidth', 1.3); hold on;
plot(best_tbl.alpha_deg, best_tbl.az_mps2, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('accel residual [m/s^2]');
legend('a_x', 'a_z', 'Location', 'best');

subplot(3, 2, 6);
plot(best_tbl.alpha_deg, best_tbl.qdot_radps2, '-o', 'LineWidth', 1.3);
grid on; xlabel('\alpha target [deg]'); ylabel('qdot residual [rad/s^2]');
title(sprintf('All grid samples: %d', height(all_tbl)));
end

function plot_full_alpha_coefficients(param, alpha_targets_deg)
alpha_deg = -20:1:90;
alpha_rad = deg2rad(alpha_deg);

if isfield(param, 'aero_fullalpha_arr') && isfield(param.aero, 'CL_full_arr')
    CL = interp1(param.aero_fullalpha_arr, param.aero.CL_full_arr, alpha_rad, 'linear', 'extrap');
    CD = interp1(param.aero_fullalpha_arr, param.aero.CD_full_arr, alpha_rad, 'linear', 'extrap');
else
    CL = interp1(param.bigalpha_arr, param.aero.CL_arr, alpha_rad, 'linear', 'extrap');
    CD = param.aero.CD0 + interp1(param.bigalpha_arr, param.aero.CD_arr, alpha_rad, 'linear', 'extrap');
end

figure('Color', 'w', 'Position', [120 90 1100 640]);
subplot(2, 1, 1);
plot(alpha_deg, CL, 'LineWidth', 1.5); hold on;
stem(alpha_targets_deg, interp1(alpha_deg, CL, alpha_targets_deg), 'filled');
grid on; ylabel('CL');
title('GJ full-alpha aerodynamic coefficients');
legend('CL table', 'trim search targets', 'Location', 'best');

subplot(2, 1, 2);
plot(alpha_deg, CD, 'LineWidth', 1.5); hold on;
stem(alpha_targets_deg, interp1(alpha_deg, CD, alpha_targets_deg), 'filled');
grid on; xlabel('Alpha [deg]'); ylabel('CD');
legend('CD table', 'trim search targets', 'Location', 'best');
end
