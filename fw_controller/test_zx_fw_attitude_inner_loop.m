%% test_zx_fw_attitude_inner_loop.m
% Fixed-wing attitude inner-loop validation for the ZX model.
%
% This bypasses the FW outer loops.  It commands roll/pitch attitudes
% directly and checks the BY-style quaternion inner loop plus elevon
% allocation.  Wingtip addprops must remain off.

clear; clc; close all;
fw_setup_paths();
clear fw_attitude_control_law;

param = init_param_zx_fw_ctrl();
dt = param.ctrl_dt;
trim = zx_fw_trim_level(param, param.fw_airspeed_trim);

fw_dir = fileparts(mfilename('fullpath'));
out_dir = fullfile(fw_dir, 'outputs', 'fw_inner_loop_outputs');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

cases = {};
cases{end+1} = make_case('roll_step_8deg', deg2rad(8), trim.theta, 5.0, true);
cases{end+1} = make_case('pitch_step_3deg', 0, trim.theta + deg2rad(3), 5.0, true);
cases{end+1} = make_case('combined_attitude', deg2rad(-6), trim.theta + deg2rad(2), 5.0, true);

fprintf('===== ZX fixed-wing attitude inner-loop test =====\n');
fprintf('Trim: Va=%.2f m/s, theta=%.3f deg, throttle=%.4f, elevon=%.3f deg\n\n', ...
    trim.Va, rad2deg(trim.theta), trim.dt_main, rad2deg(trim.delta_ae));

logs = cell(size(cases));
pass_all = true;
for i = 1:numel(cases)
    c = cases{i};
    fprintf('--- Case %d/%d: %s ---\n', i, numel(cases), c.name);
    logs{i} = run_case(c, trim, param, dt);
    m = logs{i}.metrics;

    fprintf('  final attitude err: %.4f deg\n', m.final_att_err_deg);
    fprintf('  final roll err:     %.4f deg\n', rad2deg(m.final_roll_err));
    fprintf('  final pitch err:    %.4f deg\n', rad2deg(m.final_pitch_err));
    fprintf('  final p/q norm:     %.4f rad/s\n', m.final_pq_norm);
    fprintf('  final rate norm:    %.4f rad/s\n', m.final_rate_norm);
    fprintf('  final Va err:       %.4f m/s\n', m.final_Va_err);
    fprintf('  max |addprop|:      %.4g\n', m.max_addprop);
    fprintf('  max elevon:         %.3f deg\n', rad2deg(m.max_abs_elevon));

    pass_case = m.final_att_err_deg < c.att_tol_deg && ...
                abs(m.final_roll_err) < c.rpy_tol && ...
                abs(m.final_pitch_err) < c.rpy_tol && ...
                m.final_pq_norm < c.rate_tol && ...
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

plot_inner_loop(logs);
out_png = fullfile(out_dir, 'zx_fw_attitude_inner_loop.png');
save_figure(gcf, out_png);
fprintf('Saved: %s\n', out_png);

if pass_all
    fprintf('===== Fixed-wing attitude inner-loop test passed =====\n');
else
    error('test_zx_fw_attitude_inner_loop:Failed', ...
          'At least one fixed-wing attitude inner-loop case failed.');
end

function c = make_case(name, roll_d, pitch_d, t_end, required)
c = struct();
c.name = name;
c.roll_d = roll_d;
c.pitch_d = pitch_d;
c.t_end = t_end;
c.required = required;
c.att_tol_deg = 1.0;
c.rpy_tol = deg2rad(1.20);
c.rate_tol = 0.12;
end

function log = run_case(c, trim, param, dt)
clear fw_attitude_control_law;

tspan = 0:dt:c.t_end;
n = numel(tspan);
X = zeros(13, n);
U = zeros(12, n);
EULER = zeros(3, n);
EULER_D = zeros(3, n);
ATT_ERR = zeros(1, n);
RATE_NORM = zeros(1, n);
PQ_NORM = zeros(1, n);
VA = zeros(1, n);
M_DES = zeros(3, n);

X(:, 1) = trim.x;
X(1:3, 1) = [0; 0; -30];
X(7:10, 1) = eul2quat([0, trim.theta, 0], 'ZYX')';

u_prev = [trim.dt_main * ones(8, 1); 0; 0; trim.delta_ae; trim.delta_ae];

for k = 1:n
    xk = X(:, k);
    qk = xk(7:10) / norm(xk(7:10));
    R_eb = quat2rotm(qk');
    Va_b = R_eb' * (xk(4:6) - param.wind(:));
    VA(k) = norm(Va_b);
    eul = quat2eul(qk', 'ZYX');
    EULER(:, k) = [eul(3); eul(2); eul(1)];
    q_des = eul2quat([eul(1), c.pitch_d, c.roll_d], 'ZYX')';
    EULER_D(:, k) = [c.roll_d; c.pitch_d; eul(1)];
    ATT_ERR(k) = quat_error_deg(qk, q_des);
    RATE_NORM(k) = norm(xk(11:13));
    PQ_NORM(k) = norm(xk(11:12));
    if k == n
        break;
    end

    [m_des, ~] = fw_attitude_control_law(qk, xk(11:13), q_des, zeros(3, 1), param);
    M_DES(:, k) = m_des;
    [u, ~] = zx_fw_actuator_allocation(trim.dt_main, m_des, xk, u_prev, param);
    U(:, k) = u;
    u_prev = u;

    f = @(tt, xx) tandem_zx_dynamics(tt, xx, u, param);
    [~, x_step] = Runge_Kutta4(f, [tspan(k), tspan(k + 1)], xk);
    X(:, k + 1) = x_step(:, end);
    X(7:10, k + 1) = X(7:10, k + 1) / norm(X(7:10, k + 1));
end
U(:, end) = U(:, end - 1);
M_DES(:, end) = M_DES(:, end - 1);

roll_err = wrap_to_pi_local(EULER(1, end) - c.roll_d);
pitch_err = wrap_to_pi_local(EULER(2, end) - c.pitch_d);

metrics = struct();
metrics.final_att_err_deg = ATT_ERR(end);
metrics.final_roll_err = roll_err;
metrics.final_pitch_err = pitch_err;
metrics.final_rate_norm = RATE_NORM(end);
metrics.final_pq_norm = PQ_NORM(end);
metrics.final_Va_err = abs(VA(end) - trim.Va);
metrics.max_addprop = max(max(abs(U(9:10, :))));
metrics.max_abs_elevon = max(max(abs(U(11:12, :))));

log = struct();
log.name = c.name;
log.t = tspan;
log.X = X;
log.U = U;
log.EULER = EULER;
log.EULER_D = EULER_D;
log.ATT_ERR = ATT_ERR;
log.RATE_NORM = RATE_NORM;
log.PQ_NORM = PQ_NORM;
log.VA = VA;
log.M_DES = M_DES;
log.metrics = metrics;
end

function err = quat_error_deg(q, q_des)
q = q(:)' / norm(q);
q_des = q_des(:)' / norm(q_des);
q_err = quatmultiply(quatconj(q_des), q);
q_err = q_err / norm(q_err);
err = rad2deg(2 * acos(min(max(abs(q_err(1)), -1), 1)));
end

function plot_inner_loop(logs)
figure('Color', 'w', 'Position', [80 80 1300 920]);

subplot(2, 3, 1); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.ATT_ERR, 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Attitude error [deg]');
title('Quaternion Attitude Error');
legend('Location', 'best');

subplot(2, 3, 2); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(1, :)), 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.t, rad2deg(logs{i}.EULER_D(1, :)), '--', 'LineWidth', 0.9, ...
        'DisplayName', [logs{i}.name ' command']);
end
xlabel('Time [s]'); ylabel('Roll [deg]');
title('Roll Tracking');
legend('Location', 'best');

subplot(2, 3, 3); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.EULER(2, :)), 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' actual']);
    plot(logs{i}.t, rad2deg(logs{i}.EULER_D(2, :)), '--', 'LineWidth', 0.9, ...
        'DisplayName', [logs{i}.name ' command']);
end
xlabel('Time [s]'); ylabel('Pitch [deg]');
title('Pitch Tracking');
legend('Location', 'best');

subplot(2, 3, 4); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.PQ_NORM, 'LineWidth', 1.2, ...
        'DisplayName', [logs{i}.name ' p/q']);
    plot(logs{i}.t, logs{i}.RATE_NORM, '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' full']);
end
xlabel('Time [s]'); ylabel('Rate norm [rad/s]');
title('Roll/Pitch Rate and Full Rate Norm');
legend('Location', 'best');

subplot(2, 3, 5); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, rad2deg(logs{i}.U(11, :)), 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' left']);
    plot(logs{i}.t, rad2deg(logs{i}.U(12, :)), '--', 'LineWidth', 1.0, ...
        'DisplayName', [logs{i}.name ' right']);
end
xlabel('Time [s]'); ylabel('Elevon [deg]');
title('Elevon Commands');
legend('Location', 'best');

subplot(2, 3, 6); hold on; grid on;
for i = 1:numel(logs)
    plot(logs{i}.t, logs{i}.VA, 'LineWidth', 1.2, ...
        'DisplayName', logs{i}.name);
end
xlabel('Time [s]'); ylabel('Va [m/s]');
title('Airspeed During Inner-loop Test');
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
