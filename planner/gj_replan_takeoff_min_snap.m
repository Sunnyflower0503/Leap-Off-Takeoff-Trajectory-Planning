function [traj, ref, info] = gj_replan_takeoff_min_snap(state_now, target, cfg, param)
%GJ_REPLAN_TAKEOFF_MIN_SNAP Receding-horizon constrained takeoff planner.
%
% state_now fields:
%   t, p_ned, v_ned, a_ned, theta_deg
% target fields:
%   pf, vf, af, jf
%
% The function solves a constrained minimum-snap segment from the current
% state to the terminal transition state, then returns only the first
% command sample for the controller.

if nargin < 3 || isempty(cfg)
    cfg = gj_takeoff_constraint_template();
end
if nargin < 4
    param = [];
end

p0 = rowvec(get_field_or_default(state_now, 'p_ned', [0, 0, 0]));
t_profile_start = tic;
v0 = rowvec(get_field_or_default(state_now, 'v_ned', [0, 0, 0]));
a0 = rowvec(get_field_or_default(state_now, 'a_ned', [0, 0, 0]));
j0 = rowvec(get_field_or_default(state_now, 'j_ned', [0, 0, 0]));
t_now = get_field_or_default(state_now, 't', 0);
theta_now_deg = get_field_or_default(state_now, 'theta_deg', cfg.theta_initial_deg);

pf = rowvec(target.pf);
vf = rowvec(target.vf);
af = rowvec(target.af);
jf = rowvec(target.jf);

T_remain = max(cfg.total_time_s - t_now, cfg.min_horizon_s);
preview_t = min(max(cfg.command_preview_s, eps), 0.25 * T_remain);

opts = struct();
opts.v0 = v0;
opts.a0 = a0;
opts.j0 = j0;
opts.vf = vf;
opts.af = af;
opts.jf = jf;
opts.poly_order = cfg.poly_order;
opts.coeff_regularization = cfg.coeff_regularization;
opts.enforce_end_accel = cfg.enforce_end_accel;
opts.end_accel_weight = cfg.end_accel_weight;
opts.end_jerk_weight = cfg.end_jerk_weight;
opts.qp_algorithm = cfg.qp_algorithm;
if isfield(cfg, 'x0')
    opts.x0 = cfg.x0;
end

h0 = -p0(3);
hf = -pf(3);
late_start_frac = (cfg.vx_min_late_start_ratio * cfg.total_time_s - t_now) / T_remain;
late_start_frac = min(max(late_start_frac, 0), 1);
if v0(1) < cfg.vx_min_late
    late_start_frac = max(late_start_frac, min(0.15, preview_t / T_remain));
end

ineq = struct();
ineq.n_check = cfg.n_check;
ineq.h_start_m = h0;
ineq.h_f_m = hf;
ineq.h_shape_p = cfg.h_shape_p;
ineq.h_upper_margin = cfg.h_upper_margin;
ineq.h_upper_progress_enable = cfg.h_upper_progress_enable;
ineq.h_upper_progress_tau = cfg.h_upper_progress_tau;
ineq.h_upper_progress_ratio = cfg.h_upper_progress_ratio;
ineq.h_upper_progress_power = cfg.h_upper_progress_power;
ineq.gamma_max_deg = cfg.gamma_max_deg;
ineq.x_monotonic = cfg.x_monotonic;
ineq.h_monotonic = cfg.h_monotonic;
ineq.ax_min_initial = cfg.ax_min_initial;
ineq.ax_min_frac = cfg.ax_min_frac;
ineq.vx_min_late = cfg.vx_min_late;
ineq.vx_min_late_start_frac = late_start_frac;
ineq.slack_weight = cfg.slack_weight;
ineq.slack_pass_tol = cfg.slack_pass_tol;

t_build = toc(t_profile_start);
t_solve_start = tic;
if isfield(cfg, 'realtime_solver') && strcmpi(cfg.realtime_solver, 'fast-kkt')
    traj = gj_solve_min_snap_endpoint_fast(p0, pf, T_remain, opts);
    exitflag = 1;
    solve_info = struct();
    solve_info.fval = NaN;
    solve_info.output = struct('algorithm', 'fast-kkt');
    solve_info.slack = [];
    solve_info.max_slack = NaN;
    solve_info.slack_l1 = NaN;
    solve_info.snap_cost = NaN;
    solve_info.ineq_meta = struct();
    solve_info.spec = ineq;
    solve_info.solution = [];
    solve_info.qp_algorithm = 'fast-kkt';
else
    [traj, exitflag, solve_info] = gj_solve_min_snap_constrained(p0, pf, T_remain, opts, ineq);
end
t_solve = toc(t_solve_start);
t_ref_start = tic;
sample = gj_eval_traj(traj, preview_t);
ref = make_command_ref(sample, cfg, param, theta_now_deg);
t_ref = toc(t_ref_start);

info = solve_info;
info.exitflag = exitflag;
info.T_remain = T_remain;
info.preview_t = preview_t;
info.late_start_frac = late_start_frac;
info.build_time_s = t_build;
info.solve_time_s = t_solve;
info.ref_time_s = t_ref;
info.total_time_s = t_build + t_solve + t_ref;
info.p0 = p0;
info.pf = pf;
info.v0 = v0;
info.vf = vf;
end

function ref = make_command_ref(sample, cfg, param, theta_now_deg)
p = sample.p(:, 1);
v = sample.v(:, 1);
a = sample.a(:, 1);

vx = v(1);
h_dot = -v(3);
ax = a(1);
h_ddot = -a(3);
path_speed = hypot(vx, h_dot);
gamma = atan2(h_dot, max(vx, 1e-9));
gamma_dot = (vx * h_ddot - h_dot * ax) / max(path_speed^2, 0.5^2);

if isempty(param)
    alpha_deg = max(cfg.alpha_min_deg, min(cfg.alpha_max_deg, theta_now_deg - rad2deg(gamma)));
else
    Va_for_aero = max(path_speed, cfg.command_speed_floor_mps);
    lift_specific = max(Va_for_aero * gamma_dot + param.g * cos(gamma), 0);
    qbar = 0.5 * param.rho * Va_for_aero^2;
    CL_req = param.m * lift_specific / max(qbar * param.S, eps);
    alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, theta_now_deg);
end

theta_deg = rad2deg(gamma) + alpha_deg;
theta_deg = min(max(theta_deg, cfg.theta_min_deg), cfg.theta_max_deg);
alpha_deg = theta_deg - rad2deg(gamma);

ref = struct();
ref.p_d = p;
ref.v_d = v;
ref.a_d = a;
ref.h_d = -p(3);
ref.h_dot_d = -v(3);
ref.chi_d = 0;
ref.gamma_d = gamma;
ref.alpha_d = deg2rad(alpha_deg);
ref.theta_d = deg2rad(theta_deg);
ref.Va_d = max(path_speed, cfg.command_speed_floor_mps);
ref.path_speed_mps = path_speed;
ref.gamma_deg = rad2deg(gamma);
ref.alpha_deg = alpha_deg;
ref.theta_deg = theta_deg;
end

function alpha_deg = invert_cl_to_alpha(CL_req, cfg, param, alpha_initial_deg)
persistent cache_alpha_min cache_alpha_max cache_use_full cache_alpha_grid_deg cache_CL_grid
use_full = isfield(param, 'aero_fullalpha_arr') && isfield(param.aero, 'CL_full_arr');
cache_valid = ~isempty(cache_CL_grid) ...
    && cache_alpha_min == cfg.alpha_min_deg ...
    && cache_alpha_max == cfg.alpha_max_deg ...
    && cache_use_full == use_full;
if ~cache_valid
    cache_alpha_min = cfg.alpha_min_deg;
    cache_alpha_max = cfg.alpha_max_deg;
    cache_use_full = use_full;
    cache_alpha_grid_deg = linspace(cfg.alpha_min_deg, cfg.alpha_max_deg, 721);
    alpha_grid_rad = deg2rad(cache_alpha_grid_deg);
    if use_full
        cache_CL_grid = interp1(param.aero_fullalpha_arr, param.aero.CL_full_arr, ...
            alpha_grid_rad, 'linear', 'extrap');
    else
        cache_CL_grid = interp1(param.bigalpha_arr, param.aero.CL_arr, ...
            alpha_grid_rad, 'linear', 'extrap');
    end
end

continuity_penalty = 0.002 * abs(cache_alpha_grid_deg - alpha_initial_deg);
[~, idx] = min(abs(cache_CL_grid - CL_req) + continuity_penalty);
alpha_deg = cache_alpha_grid_deg(idx);
end

function value = get_field_or_default(s, name, default_value)
if isfield(s, name)
    value = s.(name);
else
    value = default_value;
end
end

function v = rowvec(v)
v = double(v(:))';
end
