%% run_takeoff_constrained_openloop.m
% Open-loop constrained minimum-snap jump takeoff planner.
%
% This variant removes the manual intermediate waypoint. It writes the main
% path-shape requirements into a sampled QP, then derives controller-facing
% references from p/v/a/j. Va_ref is the trajectory speed and starts at zero.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

out_dir = fullfile(gj_dir, 'results', 'takeoff_constrained_openloop');
fig_dir = fullfile(out_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end

cfg = default_config();
param = init_param_zx_fw_ctrl();
param.fw_pitch_max = 95 * param.D2R;
param.fw_pitch_min = -20 * param.D2R;
param.fw_gamma_max = 70 * param.D2R;
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_du_max = 0.28;
param.moment_max = [2.4; 3.4; 0.0];

cases = make_candidates(cfg);
fprintf('===== Constrained open-loop jump takeoff sweep =====\n');
fprintf('Cases: %d, no intermediate waypoint, sampled QP inequalities.\n', numel(cases));

rows = cell(numel(cases), 1);
best = [];
best_metric = [];

for i = 1:numel(cases)
    c = cases(i);
    metric = evaluate_case(c, cfg, param);
    rows{i} = struct2table(merge_structs(c, metric));

    if isempty(best_metric) || metric.score < best_metric.score
        best = c;
        best_metric = metric;
    end

    if metric.pass || mod(i, cfg.print_stride) == 0 || i == 1 || i == numel(cases)
        fprintf('[%04d/%04d] %-52s pass=%d exit=%d score=%.2f x=%.1f h=%.1f gamma=%.0f p=%.2f T=%.2f Va=[%.1f %.1f] slack=%.2g fail=%s\n', ...
            i, numel(cases), c.name, metric.pass, metric.qp_exitflag, metric.score, ...
            c.x_f_m, c.h_f_m, c.gamma_max_deg, c.h_shape_p, c.t_total_s, metric.initial_Va_ref_mps, ...
            metric.final_Va_ref_mps, ...
            metric.qp_max_slack, metric.fail_reason);
    end
end

summary = vertcat(rows{:});
summary = sortrows(summary, {'pass', 'score'}, {'descend', 'ascend'});
writetable(summary, fullfile(out_dir, 'takeoff_constrained_openloop_summary.csv'));
save(fullfile(out_dir, 'takeoff_constrained_openloop_log.mat'), ...
    'summary', 'cases', 'cfg', 'param', 'best', 'best_metric');

plot_best(summary(1, :), cfg, param, fig_dir);

disp(' ');
disp('===== Best constrained open-loop candidates =====');
disp(summary(1:min(15, height(summary)), ...
    {'name', 'pass', 'score', 'qp_exitflag', 'qp_max_slack', ...
     'theta_initial_deg', 'x_f_m', 'h_f_m', 'h_shape_p', ...
     'gamma_max_deg', 'theta_peak_deg', 'release_thrust_accel_mps2', ...
     'V_f_mps', 'a_x_f_mps2', 'a_h_f_mps2', 't_total_s', ...
     'height_at_25_ratio', 'height_at_half_ratio', 'height_at_75_ratio', ...
     'height_at_80_ratio', ...
     'max_gamma_deg', 'initial_Va_ref_mps', 'final_Va_ref_mps', ...
     'min_late_Va_ref_mps', 'late_Va_margin_mps', 'final_Va_margin_mps', ...
     'min_theta_ref_deg', 'max_theta_ref_deg', 'final_theta_ref_deg', ...
     'theta_peak_time_ratio', 'theta_drop_to_final_deg', ...
     'max_throttle_est', 'throttle_margin', 'max_pitch_moment_fraction', 'pitch_moment_margin', ...
     'max_abs_theta_rate_degps', 'max_forward_speed_mps', ...
     'fail_reason'}));

fprintf('Saved: %s\n', fullfile(out_dir, 'takeoff_constrained_openloop_summary.csv'));
fprintf('Saved figures to: %s\n', fig_dir);
fprintf('===== Constrained open-loop sweep complete =====\n');

function cfg = default_config()
cfg.poly_order = 9;
cfg.theta_initial_set = [40];
cfg.x_f_set = 40;
cfg.h_f_set = 10;
cfg.V_f_set = [8.5, 9.0];
cfg.a_x_f_set = [0.0, 1.0];
cfg.a_h_f_set = [0.0];
cfg.t_total_set = [5.5, 6.0];
cfg.h_shape_p_set = [1.0, 1.1];
cfg.gamma_max_set = [65];

cfg.n_eval = 220;
cfg.print_stride = 25;

cfg.release.thrust_accel_mps2 = 22.0;
cfg.release.initial_thrust_accel_mps2_set = [20.0, 20.5, 21.0];
cfg.release.min_up_accel_mps2 = 0.2;

cfg.n_check = 120;
cfg.h_upper_margin = 0.25;
cfg.h_upper_progress_enable = true;
cfg.h_upper_progress_tau = 0.85;
cfg.h_upper_progress_ratio = 0.95;
cfg.h_upper_progress_power = 0.55;
cfg.x_monotonic = true;
cfg.h_monotonic = true;
cfg.ax_min_initial = 0;
cfg.ax_min_frac = 0.12;
cfg.slack_weight = 1e5;
cfg.qp_slack_pass_tol = 1e-3;
cfg.qp_hard_ineq_tol = 1e-3;

cfg.Va_aero_floor_mps = 8.0;
cfg.theta_min_deg = -10;
cfg.theta_max_deg = 65;
cfg.theta_smooth_window = 41;
cfg.theta_profile.enable = true;
cfg.theta_profile.peak_deg = 65;
cfg.theta_profile.peak_deg_set = [55, 60, 65];
cfg.theta_profile.peak_time_ratio = 0.30;
cfg.theta_profile.hold_until_ratio = 0.46;
cfg.theta_profile.final_deg = 8;
cfg.theta_profile.path_correction_weight = 0.18;
cfg.theta_profile.path_correction_limit_deg = 5.0;
cfg.final_theta_min_deg = -4;
cfg.final_theta_max_deg = 15;
cfg.final_Va_min_mps = 8.0;
cfg.late_Va_min_mps = 8.0;
cfg.late_Va_start_ratio = 0.6;
cfg.alpha_min_deg = -6;
cfg.alpha_max_deg = 85;
cfg.max_throttle_est = 0.95;
cfg.max_throttle_rate_est_per_s = 2.8;
cfg.max_theta_rate_degps = 65;
cfg.max_theta_accel_degps2 = 430;
cfg.max_pitch_moment_fraction = 1.05;
cfg.max_forward_speed_mps = 12.0;
cfg.max_altitude_overshoot_m = 0.25;
cfg.min_25_height_ratio = 0.18;
cfg.min_half_height_ratio = 0.55;
cfg.min_75_height_ratio = 0.80;
cfg.max_80_height_ratio = 0.92;
cfg.min_dx_m = -1e-7;
cfg.min_dh_m = -1e-7;
end

function cases = make_candidates(cfg)
template = struct('name', "", 'theta_initial_deg', 0, 'x_f_m', 0, ...
    'h_f_m', 0, 'V_f_mps', 0, 'a_x_f_mps2', 0, 'a_h_f_mps2', 0, ...
    't_total_s', 0, 'h_shape_p', 0, 'gamma_max_deg', 0, 'theta_peak_deg', 0, ...
    'release_thrust_accel_mps2', 0);

n = numel(cfg.theta_initial_set) * numel(cfg.x_f_set) * numel(cfg.h_f_set) ...
    * numel(cfg.V_f_set) * numel(cfg.a_x_f_set) * numel(cfg.a_h_f_set) ...
    * numel(cfg.t_total_set) * numel(cfg.h_shape_p_set) * numel(cfg.gamma_max_set) ...
    * numel(cfg.theta_profile.peak_deg_set) * numel(cfg.release.initial_thrust_accel_mps2_set);
cases = repmat(template, n, 1);
idx = 0;

for theta0 = cfg.theta_initial_set
    for x_f = cfg.x_f_set
        for h_f = cfg.h_f_set
            for V_f = cfg.V_f_set
                for ax_f = cfg.a_x_f_set
                    for ah_f = cfg.a_h_f_set
                        for T = cfg.t_total_set
                            for hp = cfg.h_shape_p_set
                                for gamma_max = cfg.gamma_max_set
                                    for theta_peak = cfg.theta_profile.peak_deg_set
                                        for release_at = cfg.release.initial_thrust_accel_mps2_set
                                            idx = idx + 1;
                                            c = template;
                                            c.theta_initial_deg = theta0;
                                            c.x_f_m = x_f;
                                            c.h_f_m = h_f;
                                            c.V_f_mps = V_f;
                                            c.a_x_f_mps2 = ax_f;
                                            c.a_h_f_mps2 = ah_f;
                                            c.t_total_s = T;
                                            c.h_shape_p = hp;
                                            c.gamma_max_deg = gamma_max;
                                            c.theta_peak_deg = theta_peak;
                                            c.release_thrust_accel_mps2 = release_at;
                                            c.name = sprintf("th%02.0f_pk%02.0f_rt%04.1f_x%02.0f_h%02.0f_v%02.0f_ax%03.1f_ah%04.1f_T%03.1f_hp%03.1f_g%02.0f", ...
                                                theta0, theta_peak, release_at, x_f, h_f, V_f, ax_f, ah_f, T, hp, gamma_max);
                                            c.name = replace(c.name, '.', 'p');
                                            c.name = replace(c.name, '-', 'm');
                                            cases(idx) = c;
                                        end
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    end
end
end

function metric = evaluate_case(c, cfg, param)
try
    problem = build_constrained_problem(c, cfg, param);
    if problem.exitflag <= 0
        metric = failed_metric("qp_infeasible");
        metric.qp_exitflag = problem.exitflag;
        metric.qp_max_slack = problem.info.max_slack;
        metric.qp_slack_l1 = problem.info.slack_l1;
        return;
    end
    t = linspace(0, c.t_total_s, cfg.n_eval);
    sample = gj_eval_traj(problem.traj, t);
    ref = derive_openloop_reference(c, sample, cfg, param);
    metric = evaluate_openloop(c, sample, ref, cfg, problem);
catch ME
    metric = failed_metric("exception_" + string(ME.identifier));
end
end

function problem = build_constrained_problem(c, cfg, param)
p0 = [0, 0, 0];
pf = [c.x_f_m, 0, -c.h_f_m];
release = release_accel_boundary(c, cfg, param);

opts = struct();
opts.v0 = [0, 0, 0];
opts.a0 = release.a_start_ned(:).';
opts.j0 = [0, 0, 0];
opts.vf = [c.V_f_mps, 0, 0];
opts.af = [c.a_x_f_mps2, 0, -c.a_h_f_mps2];
opts.jf = [0, 0, 0];
opts.poly_order = cfg.poly_order;
opts.coeff_regularization = 1e-7;
opts.enforce_end_accel = true;

ineq = struct();
ineq.n_check = cfg.n_check;
ineq.h_f_m = c.h_f_m;
ineq.h_shape_p = c.h_shape_p;
ineq.h_upper_margin = cfg.h_upper_margin;
ineq.h_upper_progress_enable = cfg.h_upper_progress_enable;
ineq.h_upper_progress_tau = cfg.h_upper_progress_tau;
ineq.h_upper_progress_ratio = cfg.h_upper_progress_ratio;
ineq.h_upper_progress_power = cfg.h_upper_progress_power;
ineq.gamma_max_deg = c.gamma_max_deg;
ineq.x_monotonic = cfg.x_monotonic;
ineq.h_monotonic = cfg.h_monotonic;
ineq.ax_min_initial = cfg.ax_min_initial;
ineq.ax_min_frac = cfg.ax_min_frac;
ineq.vx_min_late = cfg.late_Va_min_mps;
ineq.vx_min_late_start_frac = cfg.late_Va_start_ratio;
ineq.slack_weight = cfg.slack_weight;
ineq.slack_pass_tol = cfg.qp_slack_pass_tol;

problem = struct();
problem.t_breaks = [0, c.t_total_s];
problem.waypoints = [p0; pf];
problem.release = release;
[problem.traj, problem.exitflag, problem.info] = ...
    gj_solve_min_snap_constrained(p0, pf, c.t_total_s, opts, ineq);
end

function release = release_accel_boundary(c, cfg, param)
theta0 = deg2rad(c.theta_initial_deg);
at = cfg.release.thrust_accel_mps2;
if isfield(c, 'release_thrust_accel_mps2') && c.release_thrust_accel_mps2 > 0
    at = c.release_thrust_accel_mps2;
end
ax0 = at * cos(theta0);
ah0 = at * sin(theta0) - param.g;

release = struct();
release.thrust_accel_mps2 = at;
release.initial_forward_accel_mps2 = ax0;
release.initial_up_accel_mps2 = ah0;
release.a_start_ned = [ax0; 0; -ah0];
end

function ref = derive_openloop_reference(c, sample, cfg, param)
t = sample.t;
vx = sample.v(1, :);
vz = sample.v(3, :);
ax = sample.a(1, :);
az = sample.a(3, :);
jx = sample.j(1, :);
jz = sample.j(3, :);
h_dot = -vz;
h_ddot = -az;
h_jerk = -jz;

path_speed = hypot(vx, h_dot);
path_speed(1) = 0;
gamma = atan2(h_dot, max(vx, 1e-9));
gamma_dot = (vx .* h_ddot - h_dot .* ax) ./ max(path_speed.^2, 0.5^2);

Va_for_aero = max(path_speed, cfg.Va_aero_floor_mps);
lift_specific = max(Va_for_aero .* gamma_dot + param.g * cos(gamma), 0);
qbar = 0.5 * param.rho .* Va_for_aero.^2;
CL_req = param.m .* lift_specific ./ max(qbar * param.S, eps);
alpha_aero = invert_cl_to_alpha(CL_req, cfg, param, c.theta_initial_deg);
theta_aero = rad2deg(gamma) + alpha_aero;

force_x = max(ax, 0.2);
force_h = h_ddot + param.g;
force_norm = hypot(force_x, force_h);
theta_force = rad2deg(atan2(force_h, force_x));
blend = smoothstep((path_speed - 3.0) / 5.0);
theta_ref_deg = (1 - blend) .* theta_force + blend .* theta_aero;
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg);
theta_ref_deg = min(max(theta_ref_deg, cfg.theta_min_deg), cfg.theta_max_deg);
theta_ref_deg = smooth_signal(theta_ref_deg, cfg.theta_smooth_window);
theta_ref_deg(1) = c.theta_initial_deg;
theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg);
theta_ref_deg = min(max(theta_ref_deg, cfg.theta_min_deg), cfg.theta_max_deg);
theta_ref_deg(end) = min(max(theta_ref_deg(end), cfg.final_theta_min_deg), cfg.final_theta_max_deg);
alpha_ref_deg = theta_ref_deg - rad2deg(gamma);

theta_rad = deg2rad(theta_ref_deg);
theta_rate = gradient(theta_rad, t);
theta_accel = gradient(theta_rate, t);

specific_force = force_norm;
throttle_est = specific_force / max(cfg.release.thrust_accel_mps2, eps);
throttle_est = min(max(throttle_est, 0), 1.5);
specific_force_rate = (force_x .* jx + force_h .* h_jerk) ./ max(force_norm, 0.5);
throttle_rate_est = specific_force_rate / max(cfg.release.thrust_accel_mps2, eps);

ref = struct();
ref.gamma_deg = rad2deg(gamma);
ref.alpha_ref_deg = alpha_ref_deg;
ref.theta_ref_deg = theta_ref_deg;
ref.theta_rate_degps = rad2deg(theta_rate);
ref.theta_accel_degps2 = rad2deg(theta_accel);
ref.Va_ref_mps = path_speed;
ref.forward_speed_mps = vx;
ref.throttle_est = throttle_est;
ref.throttle_rate_est_per_s = throttle_rate_est;
ref.pitch_moment_est_Nm = param.J(2, 2) .* theta_accel;
ref.pitch_moment_fraction = abs(ref.pitch_moment_est_Nm) ./ max(param.moment_max(2), eps);
end

function metric = evaluate_openloop(c, sample, ref, cfg, problem)
x = sample.p(1, :);
h = -sample.p(3, :);

fail = strings(0, 1);
x_monotonic = min(diff(x)) >= cfg.min_dx_m;
h_monotonic = min(diff(h)) >= cfg.min_dh_m;
if problem.info.max_slack > cfg.qp_slack_pass_tol
    fail(end + 1) = "qp_slack_used"; %#ok<AGROW>
end
if ~x_monotonic
    fail(end + 1) = "x_not_monotonic"; %#ok<AGROW>
end
if ~h_monotonic
    fail(end + 1) = "height_not_monotonic"; %#ok<AGROW>
end
if max(h) > c.h_f_m + cfg.max_altitude_overshoot_m
    fail(end + 1) = "height_overshoot"; %#ok<AGROW>
end
if problem.traj.hard_ineq_max_violation > cfg.qp_hard_ineq_tol
    fail(end + 1) = "hard_ineq_violation"; %#ok<AGROW>
end
if max(ref.gamma_deg) > c.gamma_max_deg
    fail(end + 1) = "gamma_over_limit"; %#ok<AGROW>
end
if ref.Va_ref_mps(1) > 1e-6
    fail(end + 1) = "initial_Va_not_zero"; %#ok<AGROW>
end
if ref.Va_ref_mps(end) < cfg.final_Va_min_mps - 1e-6
    fail(end + 1) = "final_Va_too_low"; %#ok<AGROW>
end
late_idx = sample.t >= cfg.late_Va_start_ratio * c.t_total_s - eps;
min_late_Va = min(ref.Va_ref_mps(late_idx));
if min_late_Va < cfg.late_Va_min_mps - 1e-6
    fail(end + 1) = "late_Va_too_low"; %#ok<AGROW>
end
if min(ref.theta_ref_deg) < cfg.theta_min_deg || max(ref.theta_ref_deg) > cfg.theta_max_deg
    fail(end + 1) = "theta_over_limit"; %#ok<AGROW>
end
if ref.theta_ref_deg(end) < cfg.final_theta_min_deg || ref.theta_ref_deg(end) > cfg.final_theta_max_deg
    fail(end + 1) = "final_theta_not_transition"; %#ok<AGROW>
end
if min(ref.alpha_ref_deg) < cfg.alpha_min_deg || max(ref.alpha_ref_deg) > cfg.alpha_max_deg
    fail(end + 1) = "alpha_over_limit"; %#ok<AGROW>
end
if max(ref.throttle_est) > cfg.max_throttle_est
    fail(end + 1) = "throttle_over_limit"; %#ok<AGROW>
end
if max(abs(ref.throttle_rate_est_per_s)) > cfg.max_throttle_rate_est_per_s
    fail(end + 1) = "throttle_rate_over_limit"; %#ok<AGROW>
end
if max(abs(ref.theta_rate_degps)) > cfg.max_theta_rate_degps
    fail(end + 1) = "theta_rate_over_limit"; %#ok<AGROW>
end
if max(abs(ref.theta_accel_degps2)) > cfg.max_theta_accel_degps2
    fail(end + 1) = "theta_accel_over_limit"; %#ok<AGROW>
end
if max(ref.pitch_moment_fraction) > cfg.max_pitch_moment_fraction
    fail(end + 1) = "pitch_moment_over_limit"; %#ok<AGROW>
end
if max(ref.forward_speed_mps) > cfg.max_forward_speed_mps
    fail(end + 1) = "forward_speed_over_limit"; %#ok<AGROW>
end

h_25 = interp1(sample.t, h, 0.25 * c.t_total_s, 'linear');
h_half = interp1(sample.t, h, 0.5 * c.t_total_s, 'linear');
h_75 = interp1(sample.t, h, 0.75 * c.t_total_s, 'linear');
h_80 = interp1(sample.t, h, 0.80 * c.t_total_s, 'linear');
height_at_25_ratio = h_25 / max(c.h_f_m, eps);
height_at_half_ratio = h_half / max(c.h_f_m, eps);
height_at_75_ratio = h_75 / max(c.h_f_m, eps);
height_at_80_ratio = h_80 / max(c.h_f_m, eps);
if height_at_25_ratio < cfg.min_25_height_ratio
    fail(end + 1) = "early_climb_too_late"; %#ok<AGROW>
end
if height_at_half_ratio < cfg.min_half_height_ratio
    fail(end + 1) = "climb_too_late"; %#ok<AGROW>
end
if height_at_75_ratio < cfg.min_75_height_ratio
    fail(end + 1) = "late_height_not_enough"; %#ok<AGROW>
end
if height_at_80_ratio > cfg.max_80_height_ratio
    fail(end + 1) = "height_arrives_too_early"; %#ok<AGROW>
end

metric = struct();
metric.pass = isempty(fail);
metric.fail_reason = strjoin(fail, ";");
metric.qp_exitflag = problem.exitflag;
metric.qp_max_slack = problem.info.max_slack;
metric.qp_slack_l1 = problem.info.slack_l1;
metric.qp_hard_ineq_max_violation = problem.traj.hard_ineq_max_violation;
metric.snap_cost = problem.info.snap_cost;
metric.x_monotonic = x_monotonic;
metric.h_monotonic = h_monotonic;
metric.min_dx_m = min(diff(x));
metric.min_dh_m = min(diff(h));
metric.height_at_25_ratio = height_at_25_ratio;
metric.height_at_half_ratio = height_at_half_ratio;
metric.height_at_75_ratio = height_at_75_ratio;
metric.height_at_80_ratio = height_at_80_ratio;
metric.max_gamma_deg = max(ref.gamma_deg);
metric.initial_Va_ref_mps = ref.Va_ref_mps(1);
metric.final_Va_ref_mps = ref.Va_ref_mps(end);
metric.final_Va_margin_mps = ref.Va_ref_mps(end) - cfg.final_Va_min_mps;
metric.min_late_Va_ref_mps = min_late_Va;
metric.late_Va_margin_mps = min_late_Va - cfg.late_Va_min_mps;
metric.max_Va_ref_mps = max(ref.Va_ref_mps);
metric.min_theta_ref_deg = min(ref.theta_ref_deg);
metric.max_theta_ref_deg = max(ref.theta_ref_deg);
metric.final_theta_ref_deg = ref.theta_ref_deg(end);
[~, theta_peak_idx] = max(ref.theta_ref_deg);
metric.theta_peak_time_ratio = sample.t(theta_peak_idx) / max(c.t_total_s, eps);
metric.theta_drop_to_final_deg = metric.max_theta_ref_deg - metric.final_theta_ref_deg;
metric.min_alpha_ref_deg = min(ref.alpha_ref_deg);
metric.max_alpha_ref_deg = max(ref.alpha_ref_deg);
metric.max_throttle_est = max(ref.throttle_est);
metric.mean_throttle_est = mean(ref.throttle_est);
metric.throttle_margin = cfg.max_throttle_est - metric.max_throttle_est;
metric.max_throttle_rate_est_per_s = max(abs(ref.throttle_rate_est_per_s));
metric.max_abs_theta_rate_degps = max(abs(ref.theta_rate_degps));
metric.max_abs_theta_accel_degps2 = max(abs(ref.theta_accel_degps2));
metric.max_pitch_moment_est_Nm = max(abs(ref.pitch_moment_est_Nm));
metric.max_pitch_moment_fraction = max(ref.pitch_moment_fraction);
metric.pitch_moment_margin = cfg.max_pitch_moment_fraction - metric.max_pitch_moment_fraction;
metric.max_forward_speed_mps = max(ref.forward_speed_mps);
metric.max_altitude_m = max(h);
metric.score = openloop_score(c, metric);
if ~metric.pass
    metric.score = metric.score + 100;
end
if ~metric.x_monotonic || ~metric.h_monotonic
    metric.score = metric.score + 1e5;
end
end

function score = openloop_score(c, m)
score = 0;
score = score + 0.8 * c.x_f_m;
score = score + 0.35 * c.h_f_m;
score = score + 0.02 * log10(max(m.snap_cost, 1));
score = score + 40.0 * max(0, m.qp_max_slack);
score = score + 1e4 * max(0, m.qp_hard_ineq_max_violation);
score = score + 14.0 * max(0, 0.25 - m.height_at_25_ratio);
score = score + 10.0 * max(0, 0.60 - m.height_at_half_ratio);
score = score + 8.0 * max(0, 0.86 - m.height_at_75_ratio);
score = score + 14.0 * max(0, m.height_at_80_ratio - 0.92);
score = score + 4.0 * max(0, m.theta_peak_time_ratio - 0.70);
score = score + 0.3 * max(0, 18 - m.theta_drop_to_final_deg);
score = score + 18.0 * max(0, 0.12 - m.throttle_margin);
score = score + 2.5 * max(0, m.max_throttle_rate_est_per_s - 1.6);
score = score + 18.0 * max(0, 0.15 - m.pitch_moment_margin);
score = score + 12.0 * max(0, 0.8 - m.final_Va_margin_mps);
score = score + 18.0 * max(0, 0.8 - m.late_Va_margin_mps);
score = score + 0.10 * m.max_abs_theta_rate_degps;
score = score + 0.03 * m.max_abs_theta_accel_degps2;
score = score + 1.2 * max(0, m.max_forward_speed_mps - 10.0);
score = score + 0.5 * abs(m.final_theta_ref_deg - 8);
end

function metric = failed_metric(reason)
metric = struct();
metric.pass = false;
metric.fail_reason = char(reason);
metric.qp_exitflag = NaN;
metric.qp_max_slack = NaN;
metric.qp_slack_l1 = NaN;
metric.qp_hard_ineq_max_violation = NaN;
metric.snap_cost = NaN;
metric.x_monotonic = false;
metric.h_monotonic = false;
metric.min_dx_m = NaN;
metric.min_dh_m = NaN;
metric.height_at_25_ratio = NaN;
metric.height_at_half_ratio = NaN;
metric.height_at_75_ratio = NaN;
metric.height_at_80_ratio = NaN;
metric.max_gamma_deg = NaN;
metric.initial_Va_ref_mps = NaN;
metric.final_Va_ref_mps = NaN;
metric.final_Va_margin_mps = NaN;
metric.min_late_Va_ref_mps = NaN;
metric.late_Va_margin_mps = NaN;
metric.max_Va_ref_mps = NaN;
metric.min_theta_ref_deg = NaN;
metric.max_theta_ref_deg = NaN;
metric.final_theta_ref_deg = NaN;
metric.theta_peak_time_ratio = NaN;
metric.theta_drop_to_final_deg = NaN;
metric.min_alpha_ref_deg = NaN;
metric.max_alpha_ref_deg = NaN;
metric.max_throttle_est = NaN;
metric.mean_throttle_est = NaN;
metric.throttle_margin = NaN;
metric.max_throttle_rate_est_per_s = NaN;
metric.max_abs_theta_rate_degps = NaN;
metric.max_abs_theta_accel_degps2 = NaN;
metric.max_pitch_moment_est_Nm = NaN;
metric.max_pitch_moment_fraction = NaN;
metric.pitch_moment_margin = NaN;
metric.max_forward_speed_mps = NaN;
metric.max_altitude_m = NaN;
metric.score = Inf;
end

function alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, alpha_initial_deg)
alpha_grid_deg = linspace(cfg.alpha_min_deg, cfg.alpha_max_deg, 721);
alpha_grid_rad = deg2rad(alpha_grid_deg);
if isfield(param, 'aero_fullalpha_arr') && isfield(param.aero, 'CL_full_arr')
    CL_grid = interp1(param.aero_fullalpha_arr, param.aero.CL_full_arr, ...
        alpha_grid_rad, 'linear', 'extrap');
else
    CL_grid = interp1(param.bigalpha_arr, param.aero.CL_arr, ...
        alpha_grid_rad, 'linear', 'extrap');
end

alpha_deg = zeros(size(CL_req));
prev_alpha = min(max(alpha_initial_deg, cfg.alpha_min_deg), cfg.alpha_max_deg);
for i = 1:numel(CL_req)
    continuity_penalty = 0.002 * abs(alpha_grid_deg - prev_alpha);
    [~, idx] = min(abs(CL_grid - CL_req(i)) + continuity_penalty);
    alpha_deg(i) = alpha_grid_deg(idx);
    prev_alpha = alpha_deg(i);
end
end

function theta_ref_deg = apply_takeoff_pitch_profile(theta_ref_deg, t, c, cfg)
if ~isfield(cfg, 'theta_profile') || ~cfg.theta_profile.enable
    return;
end

tau = (t - t(1)) / max(t(end) - t(1), eps);
theta0 = c.theta_initial_deg;
theta_peak = cfg.theta_profile.peak_deg;
if isfield(c, 'theta_peak_deg') && c.theta_peak_deg > 0
    theta_peak = c.theta_peak_deg;
end
theta_final = cfg.theta_profile.final_deg;
peak_tau = cfg.theta_profile.peak_time_ratio;
hold_tau = cfg.theta_profile.hold_until_ratio;

rise = smoothstep(tau / max(peak_tau, eps));
rise_shape = theta0 + (theta_peak - theta0) .* rise;

drop_progress = smoothstep((tau - hold_tau) / max(1 - hold_tau, eps));
drop_shape = theta_peak + (theta_final - theta_peak) .* drop_progress;

shape = rise_shape;
shape(tau >= peak_tau) = theta_peak;
shape(tau >= hold_tau) = drop_shape(tau >= hold_tau);

correction = theta_ref_deg - shape;
correction = min(max(correction, -cfg.theta_profile.path_correction_limit_deg), ...
    cfg.theta_profile.path_correction_limit_deg);
theta_ref_deg = shape + cfg.theta_profile.path_correction_weight .* correction;

theta_ref_deg(1) = theta0;
theta_ref_deg(end) = theta_final;
end

function plot_best(row, cfg, param, fig_dir)
c = table2struct(row);
problem = build_constrained_problem(c, cfg, param);
t = linspace(0, c.t_total_s, cfg.n_eval);
sample = gj_eval_traj(problem.traj, t);
ref = derive_openloop_reference(c, sample, cfg, param);
x = sample.p(1, :);
h = -sample.p(3, :);

fig = figure('Color', 'w', 'Position', [80, 80, 1280, 760]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x, h, 'b-', 'LineWidth', 2); grid on;
xlabel('x / m'); ylabel('h / m'); title('constrained path');

nexttile;
plot(t, h, 'b-', 'LineWidth', 1.6); hold on;
yline(c.h_f_m, 'k--'); grid on;
xlabel('t / s'); ylabel('h / m'); title('height');

nexttile;
plot(t, ref.gamma_deg, 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('\gamma / deg'); title('path angle');

nexttile;
plot(t, ref.theta_ref_deg, 'r-', 'LineWidth', 1.5); hold on;
plot(t, ref.alpha_ref_deg, 'b--', 'LineWidth', 1.2); grid on;
xlabel('t / s'); ylabel('deg'); title('theta and alpha');
legend('\theta ref', '\alpha ref', 'Location', 'best');

nexttile;
plot(t, ref.Va_ref_mps, 'm-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('V_a ref / m/s'); title('Va ref from |v|');

nexttile;
plot(t, ref.throttle_est, 'k-', 'LineWidth', 1.5); grid on;
xlabel('t / s'); ylabel('estimated throttle'); title('throttle from p-v-a-j');

sgtitle(sprintf('Constrained open-loop best: %s, pass=%d, score=%.2f', ...
    string(row.name), row.pass, row.score));
exportgraphics(fig, fullfile(fig_dir, 'best_constrained_openloop.png'), 'Resolution', 180);
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 .* x);
end

function y = smooth_signal(x, window)
window = max(1, round(window));
if window <= 1 || numel(x) < 3
    y = x;
    return;
end
kernel = ones(1, window) / window;
pad = floor(window / 2);
xpad = [repmat(x(1), 1, pad), x, repmat(x(end), 1, pad)];
y = conv(xpad, kernel, 'valid');
y = y(1:numel(x));
end

function out = merge_structs(a, b)
out = a;
names = fieldnames(b);
for i = 1:numel(names)
    out.(names{i}) = b.(names{i});
end
end
