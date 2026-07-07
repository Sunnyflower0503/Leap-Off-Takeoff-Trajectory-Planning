%% test_zx_fw_level_flight_validation.m
% Fixed-wing mode validation for the ZX model.
%
% Wingtip addprops are forced off in FW mode.  The validation starts from an
% approximate straight-and-level trim and checks airspeed/altitude/course
% behavior with the BY-style quaternion attitude loop.

clear; clc; close all;
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

param = init_param_zx_fw_ctrl();
dt = param.ctrl_dt;
trim = zx_fw_trim_level(param, param.fw_airspeed_trim);

fw_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(fw_dir, 'outputs', 'fw_validation_outputs');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fprintf('===== ZX fixed-wing controller validation =====\n');
fprintf('Trim: Va=%.2f m/s, theta=%.3f deg, throttle=%.4f, elevon=%.3f deg\n', ...
    trim.Va, rad2deg(trim.theta), trim.dt_main, rad2deg(trim.delta_ae));
fprintf('Trim residual [dVx dVz dp dq]: [%.3g %.3g %.3g %.3g]\n\n', trim.residual);

cases = {};
cases{end+1} = make_case('level_hold', @(t) ref_level(t, param), 10.0, true);
cases{end+1} = make_case('altitude_step_1m', @(t) ref_altitude_step(t, param), 12.0, true);
cases{end+1} = make_case('course_step_5deg', @(t) ref_course_step(t, param), 12.0, true);

logs = cell(size(cases));
pass_all = true;
for i = 1:numel(cases)
    c = cases{i};
    fprintf('--- Case %d/%d: %s ---\n', i, numel(cases), c.name);
    logs{i} = run_case(c, trim, param, dt);
    m = logs{i}.metrics;

    fprintf('  final Va err:       %.4f m/s\n', m.final_Va_err);
    fprintf('  final altitude err: %.4f m\n', m.final_h_err);
    fprintf('  final course err:   %.4f deg\n', rad2deg(m.final_chi_err));
    fprintf('  max |addprop|:      %.4g\n', m.max_addprop);
    fprintf('  max elevon:         %.3f deg\n', rad2deg(m.max_abs_elevon));
    fprintf('  final throttle:     %.4f\n', m.final_main_mean);

    pass_case = m.final_Va_err < c.Va_tol && ...
                m.final_h_err < c.h_tol && ...
                abs(m.final_chi_err) < c.chi_tol && ...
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

plot_fw_validation(logs);
out_png = fullfile(out_dir, 'zx_fw_level_flight_validation.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);

if pass_all
    fprintf('===== Fixed-wing validation passed =====\n');
else
    error('test_zx_fw_level_flight_validation:Failed', ...
          'At least one fixed-wing validation case failed.');
end

function c = make_case(name, ref_fun, t_end, required)
c = struct();
c.name = name;
c.ref_fun = ref_fun;
c.t_end = t_end;
c.required = required;
c.Va_tol = 0.8;
c.h_tol = 0.8;
c.chi_tol = deg2rad(3.0);
end

function ref = ref_level(~, param)
ref = struct();
ref.Va_d = param.fw_airspeed_trim;
ref.h_d = 30;
ref.h_dot_d = 0;
ref.chi_d = 0;
end

function ref = ref_altitude_step(t, param)
ref = ref_level(t, param);
if t >= 2.0
    ref.h_d = 31;
end
end

function ref = ref_course_step(t, param)
ref = ref_level(t, param);
if t >= 2.0
    ref.chi_d = 5 * param.D2R;
end
end

function log = run_case(c, trim, param, dt)
clear fw_attitude_control_law zx_fw_controller;

tspan = 0:dt:c.t_end;
n = numel(tspan);
X = zeros(13, n);
U = zeros(12, n);
Va = zeros(1, n);
H = zeros(1, n);
CHI = zeros(1, n);
EULER = zeros(3, n);
REF = zeros(3, n);

X(:, 1) = trim.x;
X(1:3, 1) = [0; 0; -30];
X(7:10, 1) = eul2quat([0, trim.theta, 0], 'ZYX')';

for k = 1:n
    xk = X(:, k);
    qk = xk(7:10) / norm(xk(7:10));
    R_eb = quat2rotm(qk');
    Va_b = R_eb' * (xk(4:6) - param.wind(:));
    Va(k) = norm(Va_b);
    H(k) = -xk(3);
    CHI(k) = atan2(xk(5), xk(4));
    eul = quat2eul(qk', 'ZYX');
    EULER(:, k) = [eul(3); eul(2); eul(1)];

    ref = c.ref_fun(tspan(k));
    REF(:, k) = [ref.Va_d; ref.h_d; ref.chi_d];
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

metrics = struct();
metrics.final_Va_err = abs(Va(end) - REF(1, end));
metrics.final_h_err = abs(H(end) - REF(2, end));
metrics.final_chi_err = wrap_to_pi_local(CHI(end) - REF(3, end));
metrics.max_addprop = max(max(abs(U(9:10, :))));
metrics.max_abs_elevon = max(max(abs(U(11:12, :))));
metrics.final_main_mean = mean(U(1:8, end));

log = struct();
log.name = c.name;
log.t = tspan;
log.X = X;
log.U = U;
log.Va = Va;
log.H = H;
log.CHI = CHI;
log.EULER = EULER;
log.REF = REF;
log.metrics = metrics;
end

function plot_fw_validation(logs)
figure('Color', 'w', 'Position', [90 90 1300 920]);

subplot(2, 3, 1); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.Va, 'LineWidth', 1.2);
    plot(logs{i}.t, logs{i}.REF(1, :), '--', 'LineWidth', 0.9);
end
xlabel('Time [s]'); ylabel('Va [m/s]');
title('Airspeed');

subplot(2, 3, 2); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.H, 'LineWidth', 1.2);
    plot(logs{i}.t, logs{i}.REF(2, :), '--', 'LineWidth', 0.9);
end
xlabel('Time [s]'); ylabel('Altitude [m]');
title('Altitude');

subplot(2, 3, 3); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.CHI), 'LineWidth', 1.2);
    plot(logs{i}.t, rad2deg(logs{i}.REF(3, :)), '--', 'LineWidth', 0.9);
end
xlabel('Time [s]'); ylabel('Course [deg]');
title('Course');

subplot(2, 3, 4); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(1:2, :))', 'LineWidth', 1.0);
end
xlabel('Time [s]'); ylabel('Roll/Pitch [deg]');
title('Attitude');

subplot(2, 3, 5); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, mean(logs{i}.U(1:8, :), 1), 'LineWidth', 1.2);
end
xlabel('Time [s]'); ylabel('Main throttle');
title('Symmetric Main Throttle');

subplot(2, 3, 6); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.U(11:12, :))', 'LineWidth', 1.0);
end
xlabel('Time [s]'); ylabel('Elevon [deg]');
title('Elevons');
end

function a = wrap_to_pi_local(a)
a = mod(a + pi, 2*pi) - pi;
end
