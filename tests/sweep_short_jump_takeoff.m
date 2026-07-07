%% sweep_short_jump_takeoff.m
% Feasibility sweep for a short-distance inverse-parabola-like takeoff.
%
% Candidate shape:
%   total horizontal distance: 10/15/20 m
%   target height:             10 m
%   first half/portion rises quickly
%   second portion changes attitude toward level flight

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();
clear fw_attitude_control_law zx_fw_controller;

out_dir = fullfile(gj_dir, 'results', 'takeoff_high_aoa', 'short_jump_sweep');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

geom_cases = make_geometry_cases();
n_geom = numel(geom_cases);
geom_rows = cell(n_geom, 1);
valid_cases = [];

fprintf('===== GJ short-jump takeoff geometry sweep =====\n');
for i = 1:n_geom
    c = geom_cases(i);
    [geom, problem, ref_plan] = eval_geometry_case(c); %#ok<ASGLU>
    geom_rows{i} = struct2table(merge_structs(c, geom));

    if geom.geometry_pass
        valid_cases = [valid_cases, c]; %#ok<AGROW>
    end

    fprintf('[%02d/%02d] %s: max gamma %.2f deg, min alpha %.2f deg, pass=%d\n', ...
        i, n_geom, c.name, geom.max_gamma_ref_deg, geom.min_alpha_ref_deg, geom.geometry_pass);
end

geom_summary = vertcat(geom_rows{:});
geom_summary = sortrows(geom_summary, {'geometry_pass', 'x_total_m', 'theta_initial_deg'}, ...
    {'descend', 'ascend', 'ascend'});
writetable(geom_summary, fullfile(out_dir, 'short_jump_geometry_summary.csv'));

fprintf('\nGeometry-pass cases: %d/%d\n', numel(valid_cases), n_geom);

closedloop_cases = select_closedloop_cases(valid_cases);
n_cl = numel(closedloop_cases);
cl_rows = cell(n_cl, 1);

fprintf('\n===== GJ short-jump takeoff closed-loop sweep =====\n');
for i = 1:n_cl
    c = closedloop_cases(i);
    fprintf('[%02d/%02d] %s\n', i, n_cl, c.name);
    metrics = run_closedloop_case(c);
    cl_rows{i} = struct2table(merge_structs(c, metrics));
    fprintf('  final h err %.3f m, max h err %.3f m, Va %.3f m/s, throttle max %.3f\n', ...
        metrics.final_altitude_error_m, metrics.max_abs_altitude_error_m, ...
        metrics.final_Va_mps, metrics.max_main_throttle);
end

if n_cl > 0
    cl_summary = vertcat(cl_rows{:});
    cl_summary.score = abs(cl_summary.final_altitude_error_m) ...
        + 0.35 * cl_summary.max_abs_altitude_error_m ...
        + 0.30 * max(0, 5.0 - cl_summary.final_Va_mps) ...
        + 0.04 * cl_summary.x_total_m ...
        + 0.05 * max(0, cl_summary.max_main_throttle - 0.95) ...
        + 0.05 * max(0, cl_summary.max_abs_elevon_deg - 25) ...
        + 10.0 * double(~cl_summary.closedloop_pass);
    cl_summary = sortrows(cl_summary, 'score', 'ascend');
else
    cl_summary = table();
end

writetable(cl_summary, fullfile(out_dir, 'short_jump_closedloop_summary.csv'));
save(fullfile(out_dir, 'short_jump_sweep_log.mat'), ...
    'geom_summary', 'cl_summary', 'geom_cases', 'closedloop_cases');

if n_cl > 0
    disp(cl_summary(:, {'name', 'score', 'closedloop_pass', 'theta_initial_deg', ...
        'x_total_m', 'h_rise_fraction', 'max_gamma_ref_deg', 'min_alpha_ref_deg', ...
        'final_altitude_error_m', 'max_abs_altitude_error_m', ...
        'final_Va_mps', 'max_main_throttle'}));
end

fprintf('Saved: %s\n', fullfile(out_dir, 'short_jump_geometry_summary.csv'));
fprintf('Saved: %s\n', fullfile(out_dir, 'short_jump_closedloop_summary.csv'));
fprintf('===== Short-jump takeoff sweep complete =====\n');

function cases = make_geometry_cases()
theta_set = [60, 75, 90];
x_set = [10, 15, 20];
rise_fraction_set = [0.5, 0.7, 1.0];
Va_final_set = [5, 8];
t_total_set = [5.0, 7.0];

template = struct();
template.name = "";
template.theta_initial_deg = 0;
template.x_total_m = 0;
template.h_target_m = 10;
template.h_rise_fraction = 0;
template.Va_final_mps = 0;
template.t_total = 0;
template.alpha_final_deg = 5;

cases = repmat(template, numel(theta_set) * numel(x_set) * ...
    numel(rise_fraction_set) * numel(Va_final_set) * numel(t_total_set), 1);

idx = 0;
for th = theta_set
    for x_total = x_set
        for rise_frac = rise_fraction_set
            for Va_final = Va_final_set
                for t_total = t_total_set
                    idx = idx + 1;
                    c = template;
                    c.theta_initial_deg = th;
                    c.x_total_m = x_total;
                    c.h_rise_fraction = rise_frac;
                    c.Va_final_mps = Va_final;
                    c.t_total = t_total;
                    c.name = sprintf("th%02.0f_x%02.0f_rf%02.0f_v%02.0f_t%02.0f", ...
                        th, x_total, 100 * rise_frac, Va_final, t_total);
                    cases(idx) = c;
                end
            end
        end
    end
end
end

function [geom, problem, ref_plan] = eval_geometry_case(c)
problem = build_problem(c);
tspan = linspace(problem.t_breaks(1), problem.t_breaks(end), 500);
ref_plan = gj_make_ref_schedule(problem, tspan);
geom = geometry_metrics(ref_plan);
end

function problem = build_problem(c)
opts = struct();
opts.height_initial_m = 0.0;
opts.height_final_m = c.h_target_m;
opts.Va_final_mps = c.Va_final_mps;
opts.Va_final_min_mps = 0.0;
opts.alpha_final_deg = c.alpha_final_deg;
opts.theta_initial_deg = c.theta_initial_deg;
opts.t_total = c.t_total;
opts.range_m = c.x_total_m;
opts.jump_fraction = c.h_rise_fraction;
opts.jump_distance_m = c.x_total_m * c.h_rise_fraction;
opts.ground_roll_fraction = 0.0;
problem = gj_takeoff_problem(c.theta_initial_deg, opts);
end

function selected = select_closedloop_cases(valid_cases)
if isempty(valid_cases)
    selected = valid_cases;
    return;
end

scores = zeros(size(valid_cases));
for i = 1:numel(valid_cases)
    c = valid_cases(i);
    [geom, ~, ~] = eval_geometry_case(c);
    scores(i) = c.x_total_m ...
        + 0.10 * geom.max_gamma_ref_deg ...
        + 0.30 * max(0, 8 - geom.min_alpha_ref_deg) ...
        + 0.25 * c.t_total;
end
[~, order] = sort(scores, 'ascend');
n_select = min(12, numel(order));
selected = valid_cases(order(1:n_select));
end

function metrics = run_closedloop_case(c)
problem = build_problem(c);

param = init_param_zx_fw_ctrl();
param.ground.enable = true;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.28;
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -15 * param.D2R;
param.fw_gamma_max = 65 * param.D2R;
param.moment_max = [2.4; 3.4; 0.0];
param.K_theta = diag([8.0, 9.5, 0.2]);
param.K_omega_p = diag([10.0, 12.5, 0.2]);

adapter = struct();
adapter.use_throttle_adapter = true;
adapter.Va_min_mps = 2.0;
adapter.throttle_base = 0.54;
adapter.h_gain = 0.055;
adapter.h_dot_gain = 0.16;
adapter.Va_gain = 0.020;
adapter.boost_amp = 0.42;
adapter.boost_tau_s = 1.2;

dt = param.ctrl_dt;
tspan = problem.t_breaks(1):dt:(problem.t_breaks(end) + 3.0);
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
Va_ref = zeros(1, n);
pitch_delta = zeros(1, n);

X(1:3, 1) = [0; 0; 0];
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
U(:, end) = U(:, end - 1);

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
metrics.max_abs_altitude_error_m = max(abs(h_err));
metrics.rms_altitude_error_m = rms(h_err);
metrics.max_position_error_m = max(pos_err);
metrics.max_Va_mps = max(Va);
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
metrics.min_alpha_ref_deg = geom.min_alpha_ref_deg;
metrics.geometry_pass = geom.geometry_pass;
metrics.closedloop_pass = geom.geometry_pass ...
    && abs(metrics.final_altitude_error_m) <= 2.5 ...
    && metrics.max_abs_altitude_error_m <= 4.0 ...
    && metrics.final_Va_mps >= 3.0 ...
    && metrics.max_main_throttle <= 0.99 ...
    && metrics.max_abs_elevon_deg <= 30;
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
geom.max_altitude_ref_m = max(altitude);
geom.min_altitude_ref_m = min(altitude);
geom.min_dx_m = min(diff(s.p(1, :)));
geom.min_dh_m = min(diff(altitude));

fail_reasons = strings(0, 1);
if geom.min_dx_m < -1e-3
    fail_reasons(end + 1) = "x_not_monotonic"; %#ok<AGROW>
end
if geom.min_dh_m < -8e-2
    fail_reasons(end + 1) = "height_not_monotonic"; %#ok<AGROW>
end
if geom.max_altitude_ref_m > altitude(end) + 1e-1
    fail_reasons(end + 1) = "height_overshoot"; %#ok<AGROW>
end
if geom.min_altitude_ref_m < -1e-4
    fail_reasons(end + 1) = "below_ground"; %#ok<AGROW>
end
if geom.max_gamma_ref_deg >= 90
    fail_reasons(end + 1) = "gamma_near_vertical"; %#ok<AGROW>
end
if geom.min_alpha_ref_deg <= 0
    fail_reasons(end + 1) = "negative_alpha"; %#ok<AGROW>
end

geom.geometry_pass = isempty(fail_reasons);
geom.fail_reason = strjoin(fail_reasons, ";");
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

function out = merge_structs(a, b)
out = a;
names = fieldnames(b);
for i = 1:numel(names)
    out.(names{i}) = b.(names{i});
end
end
