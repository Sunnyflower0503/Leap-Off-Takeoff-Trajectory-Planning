%% sweep_takeoff_high_aoa_adapter.m
% Joint path/adapter sweep for the 45 deg high-AoA jump-takeoff task.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

out_dir = fullfile(gj_dir, 'results', 'takeoff_high_aoa', 'adapter_sweep');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

base_problem_opts = struct();
base_problem_opts.height_initial_m = 0.0;
base_problem_opts.height_final_m = 10.0;
base_problem_opts.Va_final_mps = 10.0;
base_problem_opts.alpha_final_deg = 5.0;
base_problem_opts.theta_initial_deg = 45.0;
base_problem_opts.t_total = 12.0;
base_problem_opts.range_m = 65.0;
base_problem_opts.jump_fraction = 0.54;
base_problem_opts.jump_distance_m = 35.0;
base_problem_opts.ground_roll_fraction = 0.0;

cases = make_cases();
n_case = numel(cases);
rows = cell(n_case, 1);

fprintf('===== GJ high-AoA takeoff adapter sweep =====\n');
for i = 1:n_case
    fprintf('[%d/%d] %s\n', i, n_case, cases(i).name);
    [metrics, adapter, problem_opts] = run_case(cases(i), base_problem_opts);
    rows{i} = flatten_row(cases(i).name, metrics, adapter, problem_opts);
    fprintf('  final h err %.3f m, max h err %.3f m, Va %.3f m/s, throttle max %.3f\n', ...
        metrics.final_altitude_error_m, metrics.max_abs_altitude_error_m, ...
        metrics.final_Va_mps, metrics.max_main_throttle);
end

summary = vertcat(rows{:});
summary.score = abs(summary.final_altitude_error_m) ...
    + 0.35 * summary.max_abs_altitude_error_m ...
    + 0.40 * max(0, 9.5 - summary.final_Va_mps) ...
    + 0.015 * summary.jump_distance_m ...
    + 0.010 * summary.range_m ...
    + 0.08 * max(0, summary.max_gamma_ref_deg - 42) ...
    + 0.20 * max(0, 5 - summary.min_alpha_ref_deg) ...
    + 1.00 * max(0, summary.max_main_throttle - 0.95) ...
    + 0.05 * max(0, summary.max_abs_elevon_deg - 20) ...
    + 3.0 * summary.throttle_saturation_fraction ...
    + 2.0 * summary.elevon_saturation_fraction ...
    + 10.0 * double(~summary.geometry_pass);
summary = sortrows(summary, 'score', 'ascend');

writetable(summary, fullfile(out_dir, 'takeoff_adapter_sweep_summary.csv'));
save(fullfile(out_dir, 'takeoff_adapter_sweep_log.mat'), 'summary', 'cases', 'base_problem_opts');

disp(summary(:, {'case_name', 'score', 'feasible', 'jump_distance_m', ...
    'range_m', 't_total', 'max_gamma_ref_deg', 'min_alpha_ref_deg', ...
    'final_altitude_error_m', 'max_abs_altitude_error_m', ...
    'final_Va_mps', 'max_main_throttle', 'max_abs_elevon_deg'}));
fprintf('Saved: %s\n', fullfile(out_dir, 'takeoff_adapter_sweep_summary.csv'));
fprintf('===== Adapter sweep complete =====\n');

function cases = make_cases()
base = struct();
base.name = "baseline";
base.jump_distance_m = 35.0;
base.range_m = 65.0;
base.t_total = 12.0;
base.throttle_base = 0.48;
base.h_gain = 0.028;
base.h_dot_gain = 0.08;
base.Va_gain = 0.030;
base.boost_amp = 0.34;
base.boost_tau_s = 1.8;
base.Va_min_mps = 4.0;

path_set = [
    25, 55, 10.5
    30, 60, 11.0
    35, 65, 12.0
    40, 70, 13.0
];
adapter_set = [
    0.48, 0.034, 0.10, 0.030, 0.34, 1.8, 4.0
    0.48, 0.040, 0.12, 0.025, 0.34, 1.8, 4.0
    0.46, 0.040, 0.12, 0.025, 0.30, 1.6, 4.0
    0.50, 0.034, 0.10, 0.025, 0.38, 1.8, 4.0
    0.48, 0.034, 0.10, 0.020, 0.34, 1.8, 5.0
];

cases = repmat(base, size(path_set, 1) * size(adapter_set, 1), 1);
idx = 0;
for ip = 1:size(path_set, 1)
    for ia = 1:size(adapter_set, 1)
        idx = idx + 1;
        c = base;
        c.jump_distance_m = path_set(ip, 1);
        c.range_m = path_set(ip, 2);
        c.t_total = path_set(ip, 3);
        c.throttle_base = adapter_set(ia, 1);
        c.h_gain = adapter_set(ia, 2);
        c.h_dot_gain = adapter_set(ia, 3);
        c.Va_gain = adapter_set(ia, 4);
        c.boost_amp = adapter_set(ia, 5);
        c.boost_tau_s = adapter_set(ia, 6);
        c.Va_min_mps = adapter_set(ia, 7);
        c.name = sprintf("d%02.0f_r%02.0f_a%d", c.jump_distance_m, c.range_m, ia);
        cases(idx) = c;
    end
end
end

function [metrics, adapter, problem_opts] = run_case(case_cfg, base_problem_opts)
problem_opts = base_problem_opts;
problem_opts.jump_distance_m = case_cfg.jump_distance_m;
problem_opts.range_m = case_cfg.range_m;
problem_opts.t_total = case_cfg.t_total;
problem_opts.jump_fraction = case_cfg.jump_distance_m / case_cfg.range_m;

problem = gj_takeoff_problem(45, problem_opts);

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

adapter = struct();
adapter.use_throttle_adapter = true;
adapter.Va_min_mps = case_cfg.Va_min_mps;
adapter.throttle_base = case_cfg.throttle_base;
adapter.h_gain = case_cfg.h_gain;
adapter.h_dot_gain = case_cfg.h_dot_gain;
adapter.Va_gain = case_cfg.Va_gain;
adapter.boost_amp = case_cfg.boost_amp;
adapter.boost_tau_s = case_cfg.boost_tau_s;

dt = param.ctrl_dt;
tspan = problem.t_breaks(1):dt:(problem.t_breaks(end) + 5.0);
n = numel(tspan);
ref_plan = gj_make_ref_schedule(problem, tspan);
ref_plan.Va_ref = max(ref_plan.Va_ref, adapter.Va_min_mps);
geom = geometry_metrics(ref_plan);

X = zeros(13, n);
U = zeros(12, n);
theta = zeros(1, n);
alpha = zeros(1, n);
gamma = zeros(1, n);
Va = zeros(1, n);
theta_ref = zeros(1, n);
alpha_ref = zeros(1, n);
pitch_delta = zeros(1, n);
Va_ref = zeros(1, n);

X(1:3, 1) = [0; 0; -problem_opts.height_initial_m];
X(4:6, 1) = [0; 0; 0];
X(7:10, 1) = eul2quat([0, deg2rad(problem.theta_initial_deg), 0], 'ZYX')';
X(11:13, 1) = [0; 0; 0];

for k = 1:n
    ref_k = gj_takeoff_ref_adapter(ref_plan, k, X(:, k), param, adapter);
    theta_ref(k) = ref_k.theta_d;
    alpha_ref(k) = ref_k.alpha_d;
    Va_ref(k) = ref_k.Va_d;

    [u, dbg] = zx_fw_controller(tspan(k), X(:, k), ref_k, param);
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

if any(~isfinite(X(:))) || any(~isfinite(U(:)))
    error('Non-finite state or command in case %s.', case_cfg.name);
end

h = -X(3, :);
p_ref = ref_plan.sample.p;
h_ref_plan = -p_ref(3, :);
h_err = h - h_ref_plan;
pos_err = vecnorm(X(1:3, :) - p_ref, 2, 1);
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
metrics.max_gamma_ref_deg = geom.max_gamma_ref_deg;
metrics.min_gamma_ref_deg = geom.min_gamma_ref_deg;
metrics.min_alpha_ref_deg = geom.min_alpha_ref_deg;
metrics.max_path_speed_mps = geom.max_path_speed_mps;
metrics.max_path_accel_mps2 = geom.max_path_accel_mps2;
metrics.min_dx_m = geom.min_dx_m;
metrics.min_dh_m = geom.min_dh_m;
metrics.geometry_pass = geom.geometry_pass;
metrics.feasible = geom.geometry_pass ...
    && abs(metrics.final_altitude_error_m) <= 1.5 ...
    && metrics.max_abs_altitude_error_m <= 2.5 ...
    && metrics.final_Va_mps >= 9.5 ...
    && metrics.max_main_throttle <= 0.98 ...
    && metrics.max_abs_elevon_deg <= 25 ...
    && metrics.min_alpha_ref_deg > 0;
end

function row = flatten_row(case_name, metrics, adapter, problem_opts)
row = struct2table(metrics);
row.case_name = string(case_name);
row.jump_distance_m = problem_opts.jump_distance_m;
row.range_m = problem_opts.range_m;
row.t_total = problem_opts.t_total;
row.throttle_base = adapter.throttle_base;
row.h_gain = adapter.h_gain;
row.h_dot_gain = adapter.h_dot_gain;
row.Va_gain = adapter.Va_gain;
row.boost_amp = adapter.boost_amp;
row.boost_tau_s = adapter.boost_tau_s;
row.Va_min_mps = adapter.Va_min_mps;
row = movevars(row, 'case_name', 'Before', 1);
end

function geom = geometry_metrics(ref_plan)
s = ref_plan.sample;
speed_path = vecnorm(s.v, 2, 1);
accel_path = vecnorm(s.a, 2, 1);
altitude = -s.p(3, :);
idx_eval = speed_path > 0.5;
if ~any(idx_eval)
    idx_eval = true(size(speed_path));
end

geom = struct();
geom.max_gamma_ref_deg = max(ref_plan.gamma_ref_deg(idx_eval));
geom.min_gamma_ref_deg = min(ref_plan.gamma_ref_deg(idx_eval));
geom.min_alpha_ref_deg = min(ref_plan.alpha_ref_deg(idx_eval));
geom.max_path_speed_mps = max(speed_path);
geom.max_path_accel_mps2 = max(accel_path);
geom.min_dx_m = min(diff(s.p(1, :)));
geom.min_dh_m = min(diff(altitude));
geom.geometry_pass = geom.min_dx_m >= -1e-3 ...
    && geom.min_dh_m >= -5e-2 ...
    && max(altitude) <= altitude(end) + 5e-2 ...
    && min(altitude) >= -1e-4 ...
    && geom.max_gamma_ref_deg < 50 ...
    && geom.min_alpha_ref_deg > 0;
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
