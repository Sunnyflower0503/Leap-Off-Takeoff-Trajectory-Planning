%% test_zx_fw_controller_smoke.m
% Smoke test for the fixed-wing controller framework.
%
% This test verifies interfaces and finite outputs.  It is not a trimmed
% fixed-wing performance validation yet.

clear; clc; close all;
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

param = init_param_zx_fw_ctrl();
dt = param.ctrl_dt;
tspan = 0:dt:2.0;

fw_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(fw_dir, 'outputs', 'fw_smoke_outputs');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

ref = struct();
ref.Va_d = param.fw_airspeed_trim;
ref.h_d = 30;
ref.h_dot_d = 0;
ref.chi_d = 0;

X = zeros(13, numel(tspan));
U = zeros(12, numel(tspan));
X(1:3, 1) = [0; 0; -30];
X(4:6, 1) = [param.fw_airspeed_trim; 0; 0];
X(7:10, 1) = eul2quat([0, 0, 0], 'ZYX')';

fprintf('===== ZX fixed-wing controller smoke test =====\n');
for k = 1:numel(tspan)-1
    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref, param);
    U(:, k) = u;
    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], X(:, k));
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, end - 1);

assert(all(isfinite(X(:, end))), 'FW smoke test state became non-finite.');
assert(all(isfinite(U(:, end))), 'FW smoke test command became non-finite.');

fprintf('Final position: [%.3f %.3f %.3f] m\n', X(1:3, end));
fprintf('Final velocity: [%.3f %.3f %.3f] m/s\n', X(4:6, end));
fprintf('Final main throttle mean: %.4f\n', mean(U(1:8, end)));
fprintf('Final elevons: [%.3f %.3f] deg\n', rad2deg(U(11:12, end)));

figure('Color', 'w', 'Position', [100 100 1150 760]);
subplot(3, 1, 1);
plot(tspan, X(1:3, :)', 'LineWidth', 1.2); grid on;
ylabel('Position [m]'); legend('X_N', 'Y_E', 'Z_D', 'Location', 'best');
title('FW Smoke Test');

subplot(3, 1, 2);
plot(tspan, X(4:6, :)', 'LineWidth', 1.2); grid on;
ylabel('Velocity [m/s]'); legend('V_N', 'V_E', 'V_D', 'Location', 'best');

subplot(3, 1, 3);
plot(tspan, U(1, :), 'LineWidth', 1.2); hold on;
plot(tspan, rad2deg(U(11:12, :))', 'LineWidth', 1.2);
grid on; xlabel('Time [s]');
ylabel('Throttle / elevon [deg]');
legend('Main throttle', '\delta_{aeL}', '\delta_{aeR}', 'Location', 'best');

out_png = fullfile(out_dir, 'zx_fw_smoke.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);
fprintf('===== FW smoke test complete =====\n');
