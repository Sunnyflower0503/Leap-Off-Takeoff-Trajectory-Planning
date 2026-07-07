%% test_zx_fw_path_tracking.m
% Fixed-wing path tracking validation for the ZX model.
%
% This script is the FW counterpart of the MC outer-loop/path tracking
% tests.  Path guidance converts lateral path error into a desired course
% angle, then calls zx_fw_controller.  Wingtip addprops must remain off.

clear; clc; close all;
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

param = init_param_zx_fw_ctrl();
dt = param.ctrl_dt;
trim = zx_fw_trim_level(param, param.fw_airspeed_trim);

fw_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(fw_dir, 'outputs', 'fw_path_tracking_outputs');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

cases = {};
cases{end+1} = make_case('straight_line_capture', 'line', 28.0, [0; -4; -30], true);
cases{end+1} = make_case('gentle_s_path', 'sine', 36.0, [0; 0; -30], true);
cases{end+1} = make_case('circular_arc_path', 'arc', 38.0, [0; 0; -30], true);

fprintf('===== ZX fixed-wing path tracking validation =====\n');
fprintf('Trim: Va=%.2f m/s, theta=%.3f deg, throttle=%.4f, elevon=%.3f deg\n\n', ...
    trim.Va, rad2deg(trim.theta), trim.dt_main, rad2deg(trim.delta_ae));

logs = cell(size(cases));
pass_all = true;
for i = 1:numel(cases)
    c = cases{i};
    fprintf('--- Case %d/%d: %s ---\n', i, numel(cases), c.name);
    logs{i} = run_case(c, trim, param, dt);
    m = logs{i}.metrics;

    fprintf('  final cross-track: %.4f m\n', m.final_cross_track);
    fprintf('  rms cross-track:   %.4f m\n', m.rms_cross_track);
    fprintf('  final altitude err: %.4f m\n', m.final_h_err);
    fprintf('  final Va err:       %.4f m/s\n', m.final_Va_err);
    fprintf('  max |roll|:         %.3f deg\n', rad2deg(m.max_abs_roll));
    fprintf('  max |pitch|:        %.3f deg\n', rad2deg(m.max_abs_pitch));
    fprintf('  max |addprop|:      %.4g\n', m.max_addprop);

    pass_case = abs(m.final_cross_track) < c.final_xt_tol && ...
                m.rms_cross_track < c.rms_xt_tol && ...
                m.final_h_err < c.h_tol && ...
                m.final_Va_err < c.Va_tol && ...
                m.max_addprop < 1e-12;
    logs{i}.pass = pass_case;
    if c.required
        pass_all = pass_all && pass_case;
    end
    if pass_case
        fprintf('  result: PASS\n\n');
    else
        fprintf('  result: FAIL\n\n');
    end
end

plot_path_summary(logs);
out_png = fullfile(out_dir, 'zx_fw_path_tracking_summary.png');
save_figure(gcf, out_png);
fprintf('Saved: %s\n', out_png);

plot_state_summary(logs);
out_png = fullfile(out_dir, 'zx_fw_path_tracking_states.png');
save_figure(gcf, out_png);
fprintf('Saved: %s\n', out_png);

if pass_all
    fprintf('===== Fixed-wing path tracking validation passed =====\n');
else
    error('test_zx_fw_path_tracking:Failed', ...
          'At least one fixed-wing path tracking case failed.');
end

function c = make_case(name, path_type, t_end, p0, required)
c = struct();
c.name = name;
c.path_type = path_type;
c.t_end = t_end;
c.p0 = p0;
c.required = required;
c.final_xt_tol = 0.55;
c.rms_xt_tol = 1.20;
c.h_tol = 0.70;
c.Va_tol = 0.50;
c.course_correction_gain = 0.16;
c.course_correction_max = deg2rad(18);
end

function log = run_case(c, trim, param, dt)
clear fw_attitude_control_law zx_fw_controller;

tspan = 0:dt:c.t_end;
n = numel(tspan);
X = zeros(13, n);
U = zeros(12, n);
REFP = zeros(3, n);
REF = zeros(3, n);       % [Va_d; h_d; chi_d]
CHI_PATH = zeros(1, n);
CROSS_TRACK = zeros(1, n);
VA = zeros(1, n);
H = zeros(1, n);
CHI = zeros(1, n);
EULER = zeros(3, n);     % [roll; pitch; yaw]

X(:, 1) = trim.x;
X(1:3, 1) = c.p0;
X(4:6, 1) = [param.fw_airspeed_trim; 0; 0];
X(7:10, 1) = eul2quat([0, trim.theta, 0], 'ZYX')';

for k = 1:n
    xk = X(:, k);
    qk = xk(7:10) / norm(xk(7:10));
    R_eb = quat2rotm(qk');
    Va_b = R_eb' * (xk(4:6) - param.wind(:));
    VA(k) = norm(Va_b);
    H(k) = -xk(3);
    CHI(k) = atan2(xk(5), xk(4));
    eul = quat2eul(qk', 'ZYX');
    EULER(:, k) = [eul(3); eul(2); eul(1)];

    [ref, path_dbg] = path_guidance(tspan(k), xk, c, param);
    REFP(:, k) = path_dbg.p_path;
    REF(:, k) = [ref.Va_d; ref.h_d; ref.chi_d];
    CHI_PATH(k) = path_dbg.chi_path;
    CROSS_TRACK(k) = path_dbg.cross_track;

    if k == n
        break;
    end

    [u, ~] = zx_fw_controller(tspan(k), xk, ref, param);
    U(:, k) = u;
    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], xk);
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, end - 1);

idx_eval = tspan >= min(8.0, 0.35 * c.t_end);

metrics = struct();
metrics.final_cross_track = CROSS_TRACK(end);
metrics.rms_cross_track = sqrt(mean(CROSS_TRACK(idx_eval).^2));
metrics.final_h_err = abs(H(end) - REF(2, end));
metrics.final_Va_err = abs(VA(end) - REF(1, end));
metrics.max_abs_roll = max(abs(EULER(1, :)));
metrics.max_abs_pitch = max(abs(EULER(2, :)));
metrics.max_addprop = max(max(abs(U(9:10, :))));

log = struct();
log.name = c.name;
log.t = tspan;
log.X = X;
log.U = U;
log.REFP = REFP;
log.REF = REF;
log.CHI_PATH = CHI_PATH;
log.CROSS_TRACK = CROSS_TRACK;
log.VA = VA;
log.H = H;
log.CHI = CHI;
log.EULER = EULER;
log.metrics = metrics;
end

function [ref, dbg] = path_guidance(~, x, c, param)
p = x(1:3);
x_along = max(p(1), 0);
h_path = 30;

switch c.path_type
    case 'line'
        y_path = 0;
        dy_dx = 0;
    case 'sine'
        amp = 4.0;
        wave_num = 0.028;
        y_path = amp * sin(wave_num * x_along);
        dy_dx = amp * wave_num * cos(wave_num * x_along);
    case 'arc'
        radius = 1100.0;
        x_clip = min(x_along, 0.85 * radius);
        y_path = radius - sqrt(max(radius^2 - x_clip^2, 1e-6));
        dy_dx = x_clip / sqrt(max(radius^2 - x_clip^2, 1e-6));
    otherwise
        error('test_zx_fw_path_tracking:BadPath', 'Unknown path type "%s".', c.path_type);
end

chi_path = atan2(dy_dx, 1);
cross_track = p(2) - y_path;
chi_corr = atan(c.course_correction_gain * cross_track);
chi_corr = min(max(chi_corr, -c.course_correction_max), c.course_correction_max);
chi_d = wrap_to_pi_local(chi_path - chi_corr);

ref = struct();
ref.Va_d = param.fw_airspeed_trim;
ref.h_d = h_path;
ref.h_dot_d = 0;
ref.chi_d = chi_d;

dbg = struct();
dbg.p_path = [x_along; y_path; -h_path];
dbg.chi_path = chi_path;
dbg.cross_track = cross_track;
end

function plot_path_summary(logs)
figure('Color', 'w', 'Position', [80 80 1300 820]);

subplot(2, 2, 1); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.X(1, :), logs{i}.X(2, :), 'LineWidth', 1.4, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.REFP(1, :), logs{i}.REFP(2, :), '--', 'LineWidth', 1.1, ...
        'DisplayName', [logs{i}.name ' reference']);
end
xlabel('X_N [m]'); ylabel('Y_E [m]');
title('Horizontal Path Tracking');
axis equal;
legend('Location', 'best');

subplot(2, 2, 2); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.CROSS_TRACK, 'LineWidth', 1.3, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Cross-track error [m]');
title('Cross-track Error');
legend('Location', 'best');

subplot(2, 2, 3); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.CHI), 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.t, rad2deg(logs{i}.REF(3, :)), '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' command']);
end
xlabel('Time [s]'); ylabel('Course [deg]');
title('Course Command and Response');
legend('Location', 'best');

subplot(2, 2, 4); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.H, 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.t, logs{i}.REF(2, :), '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' command']);
end
xlabel('Time [s]'); ylabel('Altitude [m]');
title('Altitude');
legend('Location', 'best');
end

function plot_state_summary(logs)
figure('Color', 'w', 'Position', [100 100 1300 930]);

subplot(2, 3, 1); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.VA, 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.t, logs{i}.REF(1, :), '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' command']);
end
xlabel('Time [s]'); ylabel('Va [m/s]');
title('Airspeed');
legend('Location', 'best');

subplot(2, 3, 2); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(1, :)), 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Roll [deg]');
title('Euler Roll');
legend('Location', 'best');

subplot(2, 3, 3); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(2, :)), 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Pitch [deg]');
title('Euler Pitch');
legend('Location', 'best');

subplot(2, 3, 4); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(3, :)), 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Yaw [deg]');
title('Euler Yaw');
legend('Location', 'best');

subplot(2, 3, 5); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, mean(logs{i}.U(1:8, :), 1), 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Main throttle');
title('Symmetric Main Throttle');
legend('Location', 'best');

subplot(2, 3, 6); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.U(11, :)), 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' left']);
    plot(logs{i}.t, rad2deg(logs{i}.U(12, :)), '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' right']);
end
xlabel('Time [s]'); ylabel('Elevon [deg]');
title('Elevons');
legend('Location', 'best');
end

function a = wrap_to_pi_local(a)
a = mod(a + pi, 2*pi) - pi;
end

function save_figure(fig, out_png)
axs = findall(fig, 'Type', 'axes');
for i = 1:numel(axs)
    if isprop(axs(i), 'Toolbar') && ~isempty(axs(i).Toolbar)
        axs(i).Toolbar.Visible = 'off';
    end
end
drawnow;
print(fig, out_png, '-dpng', '-r180');
end
