%% verify_gj_model_fw_copy.m
% Verify that the copied GJ model and fixed-wing controller run independently.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
model_dir = fullfile(gj_dir, 'model');
fw_dir = fullfile(gj_dir, 'fw_controller');
results_dir = fullfile(gj_dir, 'results');
model_out_dir = fullfile(results_dir, 'model_validation');
fw_out_dir = fullfile(results_dir, 'fw_controller_validation');

if ~exist(model_out_dir, 'dir')
    mkdir(model_out_dir);
end
if ~exist(fw_out_dir, 'dir')
    mkdir(fw_out_dir);
end

addpath(model_dir, '-begin');
addpath(fw_dir, '-begin');
fw_setup_paths();

fprintf('===== GJ copied model/FW controller verification =====\n');
fprintf('GJ root: %s\n', gj_dir);
fprintf('init_param_zx:       %s\n', which('init_param_zx'));
fprintf('tandem_zx_dynamics:  %s\n', which('tandem_zx_dynamics'));
fprintf('zx_fw_controller:    %s\n', which('zx_fw_controller'));

assert(contains(which('init_param_zx'), fullfile('GJ', 'model')), ...
    'init_param_zx must resolve to GJ/model.');
assert(contains(which('tandem_zx_dynamics'), fullfile('GJ', 'model')), ...
    'tandem_zx_dynamics must resolve to GJ/model.');
assert(contains(which('zx_fw_controller'), fullfile('GJ', 'fw_controller')), ...
    'zx_fw_controller must resolve to GJ/fw_controller.');

param_model = init_param_zx();
run_aero_alpha_sweep(param_model, model_out_dir);
run_ground_liftoff_sanity(param_model, model_out_dir);
run_fw_controller_smoke(fw_out_dir);

fprintf('===== GJ verification complete =====\n');
fprintf('Model outputs: %s\n', model_out_dir);
fprintf('FW outputs:    %s\n', fw_out_dir);

function run_aero_alpha_sweep(param, out_dir)
fprintf('\n--- Aerodynamic high-AoA sweep ---\n');
Va = 12.0;
alphas = deg2rad(-20:2:60);
n = numel(alphas);
Fx = zeros(1, n);
Fz = zeros(1, n);
My = zeros(1, n);
CL_est = zeros(1, n);
CD_est = zeros(1, n);
qbar = 0.5 * param.rho * Va^2;
Sref = param.S + param.S_free + sum(param.S_slip(:));

R_eb = eye(3);
omega_b = zeros(3, 1);
delta_t = zeros(8, 1);

for i = 1:n
    alpha = alphas(i);
    Ve = [Va * cos(alpha); 0; Va * sin(alpha)];
    [f_a, m_a] = tandem_aero_fm(Ve, R_eb, omega_b, 0, 0, delta_t, param);
    Fx(i) = f_a(1);
    Fz(i) = f_a(3);
    My(i) = m_a(2);

    CD_est(i) = -Fx(i) / max(qbar * Sref, 1e-9);
    CL_est(i) = -Fz(i) / max(qbar * Sref, 1e-9);
end

assert(all(isfinite(Fx)) && all(isfinite(Fz)) && all(isfinite(My)), ...
    'Aero sweep produced non-finite values.');

tbl = table(rad2deg(alphas(:)), Fx(:), Fz(:), My(:), CL_est(:), CD_est(:), ...
    'VariableNames', {'alpha_deg', 'Fx_N', 'Fz_N', 'My_Nm', 'CL_est', 'CD_est'});
writetable(tbl, fullfile(out_dir, 'aero_high_aoa_sweep.csv'));

figure('Color', 'w', 'Position', [120 90 1200 760]);
subplot(3, 1, 1);
plot(rad2deg(alphas), Fx, 'LineWidth', 1.3); hold on;
plot(rad2deg(alphas), Fz, 'LineWidth', 1.3);
grid on; ylabel('Force [N]');
legend('F_x body', 'F_z body', 'Location', 'best');
title('GJ model aerodynamic sweep');

subplot(3, 1, 2);
plot(rad2deg(alphas), My, 'LineWidth', 1.3);
grid on; ylabel('M_y [Nm]');

subplot(3, 1, 3);
plot(rad2deg(alphas), CL_est, 'LineWidth', 1.3); hold on;
plot(rad2deg(alphas), CD_est, 'LineWidth', 1.3);
grid on; xlabel('Alpha [deg]'); ylabel('Estimated coeff');
legend('CL est', 'CD est', 'Location', 'best');

out_png = fullfile(out_dir, 'aero_high_aoa_sweep.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved aero sweep: %s\n', out_png);
end

function run_ground_liftoff_sanity(param, out_dir)
fprintf('\n--- Ground/liftoff model sanity ---\n');
param.ground.enable = true;
param.prop_angle = (pi / 2) * ones(8, 1);

dt = param.ctrl_dt;
tspan = 0:dt:2.0;
x0 = zeros(13, 1);
x0(1:3) = [0; 0; param.ground.z];
x0(7:10) = eul2quat([0, 0, 0], 'ZYX')';

u = zeros(12, 1);
u(1:8) = balanced_mc_throttle(1.05 * param.m * param.g, param);

f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
[~, X] = Runge_Kutta4(f, tspan, x0);
altitude = -X(3, :);

assert(all(isfinite(X(:))), 'Ground/liftoff sanity produced non-finite states.');
assert(max(altitude) > 0.1, 'Liftoff sanity did not climb above 0.1 m.');

figure('Color', 'w', 'Position', [140 110 900 520]);
subplot(2, 1, 1);
plot(tspan, altitude, 'LineWidth', 1.3);
grid on; ylabel('Altitude [m]');
title('GJ model ground/liftoff sanity');
subplot(2, 1, 2);
plot(tspan, -X(6, :), 'LineWidth', 1.3);
grid on; ylabel('Vertical speed up+ [m/s]'); xlabel('Time [s]');

out_png = fullfile(out_dir, 'ground_liftoff_sanity.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved liftoff sanity: %s\n', out_png);
end

function run_fw_controller_smoke(out_dir)
fprintf('\n--- FW controller copy smoke ---\n');
clear fw_attitude_control_law zx_fw_controller;

param = init_param_zx_fw_ctrl();
dt = param.ctrl_dt;
tspan = 0:dt:2.0;

ref = struct();
ref.Va_d = param.fw_airspeed_trim;
ref.h_d = 30;
ref.h_dot_d = 0;
ref.chi_d = 0;

X = zeros(13, numel(tspan));
U = zeros(12, numel(tspan));
theta_cmd = zeros(1, numel(tspan));
Va_log = zeros(1, numel(tspan));
X(1:3, 1) = [0; 0; -30];
X(4:6, 1) = [param.fw_airspeed_trim; 0; 0];
X(7:10, 1) = eul2quat([0, 0, 0], 'ZYX')';

for k = 1:numel(tspan)-1
    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref, param);
    U(:, k) = u;
    theta_cmd(k) = dbg.theta_cmd;
    Va_log(k) = dbg.Va;
    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], X(:, k));
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, end - 1);
theta_cmd(end) = theta_cmd(end - 1);
Va_log(end) = Va_log(end - 1);

assert(all(isfinite(X(:))), 'FW smoke state became non-finite.');
assert(all(isfinite(U(:))), 'FW smoke command became non-finite.');

figure('Color', 'w', 'Position', [100 100 1150 820]);
subplot(4, 1, 1);
plot(tspan, X(1:3, :)', 'LineWidth', 1.2);
grid on; ylabel('Position [m]');
legend('X_N', 'Y_E', 'Z_D', 'Location', 'best');
title('GJ FW controller smoke');

subplot(4, 1, 2);
plot(tspan, X(4:6, :)', 'LineWidth', 1.2);
grid on; ylabel('Velocity [m/s]');
legend('V_N', 'V_E', 'V_D', 'Location', 'best');

subplot(4, 1, 3);
plot(tspan, Va_log, 'LineWidth', 1.2); hold on;
plot(tspan, rad2deg(theta_cmd), 'LineWidth', 1.2);
grid on; ylabel('Va / theta cmd');
legend('Va [m/s]', '\theta cmd [deg]', 'Location', 'best');

subplot(4, 1, 4);
plot(tspan, mean(U(1:8, :), 1), 'LineWidth', 1.2); hold on;
plot(tspan, rad2deg(U(11:12, :))', 'LineWidth', 1.2);
grid on; xlabel('Time [s]'); ylabel('Throttle / elevon');
legend('Main throttle mean', '\delta_{aeL} [deg]', '\delta_{aeR} [deg]', 'Location', 'best');

out_png = fullfile(out_dir, 'fw_controller_smoke.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved FW smoke: %s\n', out_png);
fprintf('Final state finite. Final mean throttle %.4f, elevons [%.3f %.3f] deg\n', ...
    mean(U(1:8, end)), rad2deg(U(11, end)), rad2deg(U(12, end)));
end

function u_main = balanced_mc_throttle(total_thrust, param)
xf = mean(param.prop_pos(1:4, 1));
xr = abs(mean(param.prop_pos(5:8, 1)));
front_thrust = total_thrust / (4 * (1 + xf / xr));
rear_thrust = front_thrust * xf / xr;

u_front = throttle_for_static_thrust(front_thrust, param);
u_rear = throttle_for_static_thrust(rear_thrust, param);
u_main = [u_front * ones(4, 1); u_rear * ones(4, 1)];
end

function u = throttle_for_static_thrust(thrust, param)
lo = 0;
hi = 1;
for iter = 1:60
    mid = 0.5 * (lo + hi);
    T_mid = tandem_rotor_thrust(mid, 0, 0, 0, 1, param, pi / 2);
    if T_mid >= thrust
        hi = mid;
    else
        lo = mid;
    end
end
u = 0.5 * (lo + hi);
end
