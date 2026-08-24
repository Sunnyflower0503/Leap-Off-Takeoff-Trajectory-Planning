function plan = tp_plan_qp(request, cfg)
%TP_PLAN_QP Solve and audit one full constrained-QP trajectory.
%
% plan = tp_plan_qp(request, cfg)
%
% Inputs use NED coordinates: x north/forward, y east/right, z down.
% Height is therefore -z.  The function is purely kinematic and does not
% load or call an aircraft, actuator, controller, or ground model.

if nargin < 1 || isempty(request), request = tp_default_request("50m"); end
if nargin < 2 || isempty(cfg), cfg = tp_default_config(); end
request = validate_request(request);

p0 = request.initial.p_ned_m;
pf = request.target.p_ned_m;
T = request.duration_s;
opts = solver_options(request, cfg);
spec = constraint_spec(request, cfg);

timer = tic;
[trajectory, exitflag, info] = gj_solve_min_snap_constrained( ...
    p0, pf, T, opts, spec);
solve_time_s = toc(timer);
info.exitflag = exitflag;
info.solve_time_s = solve_time_s;

time_s = linspace(0, T, cfg.audit.n_eval);
sample = gj_eval_traj(trajectory, time_s);
constraint_table = make_constraint_table(request.name, info, cfg.audit);
metrics = audit_plan(request, cfg, trajectory, sample, info, ...
    constraint_table, solve_time_s);

plan = struct();
plan.kind = "full-constrained-qp";
plan.version = cfg.version;
plan.request = request;
plan.config = cfg;
plan.options = opts;
plan.constraint_spec = spec;
plan.trajectory = trajectory;
plan.sample = sample;
plan.info = info;
plan.constraints = constraint_table;
plan.metrics = metrics;
end

function request = validate_request(request)
required_top = {'name', 'initial', 'target', 'duration_s'};
if ~all(isfield(request, required_top))
    error('TP:PlanQP:BadRequest', ...
        'Request must contain name, initial, target, and duration_s.');
end
initial_fields = {'p_ned_m', 'v_ned_mps', 'a_ned_mps2', 'j_ned_mps3'};
target_fields = initial_fields;
if ~all(isfield(request.initial, initial_fields)) ...
        || ~all(isfield(request.target, target_fields))
    error('TP:PlanQP:BadRequest', ...
        'Initial and target must contain NED p/v/a/j fields.');
end
for k = 1:numel(initial_fields)
    name = initial_fields{k};
    request.initial.(name) = vector3(request.initial.(name), ['initial.', name]);
    request.target.(name) = vector3(request.target.(name), ['target.', name]);
end
request.name = string(request.name);
request.duration_s = double(request.duration_s);
if ~(isscalar(request.duration_s) && isfinite(request.duration_s) ...
        && request.duration_s > 0)
    error('TP:PlanQP:BadDuration', 'duration_s must be a positive scalar.');
end
end

function value = vector3(value, name)
value = double(value(:)');
if numel(value) ~= 3 || any(~isfinite(value))
    error('TP:PlanQP:BadVector', '%s must contain three finite values.', name);
end
end

function opts = solver_options(request, cfg)
opts = struct();
opts.v0 = request.initial.v_ned_mps;
opts.a0 = request.initial.a_ned_mps2;
opts.j0 = request.initial.j_ned_mps3;
opts.vf = request.target.v_ned_mps;
opts.af = request.target.a_ned_mps2;
opts.jf = request.target.j_ned_mps3;
opts.poly_order = cfg.solver.poly_order;
opts.coeff_regularization = cfg.solver.coeff_regularization;
opts.enforce_end_accel = cfg.solver.enforce_end_accel;
opts.enforce_end_jerk = cfg.solver.enforce_end_jerk;
opts.end_accel_weight = cfg.solver.end_accel_weight;
opts.end_jerk_weight = cfg.solver.end_jerk_weight;
opts.qp_algorithm = cfg.solver.qp_algorithm;
end

function spec = constraint_spec(request, cfg)
spec = cfg.constraints;
height_start_m = -request.initial.p_ned_m(3);
height_final_m = -request.target.p_ned_m(3);
spec.h_start_m = height_start_m;
spec.h_f_m = height_final_m;
spec.phase_height_origin_m = height_start_m;
spec.phase_height_total_delta_m = height_final_m - height_start_m;
end

function constraints = make_constraint_table(case_name_value, info, audit)
n_soft = info.n_soft_constraints;
n_hard = numel(info.ineq_meta.hard);
n = n_soft + n_hard;
case_name = repmat(string(case_name_value), n, 1);
constraint_class = strings(n, 1);
kind = strings(n, 1);
time_s = nan(n, 1);
qp_margin = info.qp_inequality_margin(:);
multiplier = info.qp_inequality_multiplier(:);
semantic_margin = nan(n, 1);
slack = zeros(n, 1);

for k = 1:n_soft
    meta = info.ineq_meta.soft{k};
    constraint_class(k) = "soft";
    kind(k) = string(meta.kind);
    time_s(k) = meta.t;
    semantic_margin(k) = info.soft_constraint_margin(k);
    slack(k) = info.slack(k);
end
for k = 1:n_hard
    row = n_soft + k;
    meta = info.ineq_meta.hard{k};
    constraint_class(row) = "hard";
    kind(row) = string(meta.kind);
    time_s(row) = meta.t;
    semantic_margin(row) = info.hard_constraint_margin(k);
end
active = qp_margin <= audit.active_margin_tolerance ...
    & multiplier >= audit.active_multiplier_tolerance;
constraints = table(case_name, constraint_class, kind, time_s, ...
    qp_margin, semantic_margin, slack, multiplier, active);
end

function metrics = audit_plan(request, cfg, trajectory, sample, info, ...
        constraints, solve_time_s)
p0 = request.initial.p_ned_m(:);
v0 = request.initial.v_ned_mps(:);
a0 = request.initial.a_ned_mps2(:);
j0 = request.initial.j_ned_mps3(:);
pf = request.target.p_ned_m(:);
vf = request.target.v_ned_mps(:);
af = request.target.a_ned_mps2(:);
jf = request.target.j_ned_mps3(:);
T = request.duration_s;
t = sample.t;
tau = t / T;

[height_ref, height_lower, height_upper, ~, phase_id] = ...
    gj_takeoff_height_schedule(tau, -p0(3), -pf(3), ...
    info.spec, T);
height_m = -sample.p(3, :);
vx_mps = sample.v(1, :);
height_rate_mps = -sample.v(3, :);
ax_mps2 = sample.a(1, :);
early = t <= info.spec.ax_min_frac * T + eps;
late = t >= info.spec.vx_min_late_start_frac * T - eps;

semantic_violation = [height_lower - height_m, ...
    height_m - height_upper, info.spec.ax_min_initial - ax_mps2(early), 0];
hard_violation = [height_rate_mps ...
    - tand(info.spec.gamma_max_deg) * vx_mps, ...
    -vx_mps, -height_rate_mps, ...
    info.spec.vx_min_late - vx_mps(late), ...
    -diff(sample.p(1, :)), -diff(height_m), 0];

knots = info.spec.phase_height_tau;
plateau_width = knots(3) - knots(2);
boost = phase_id == 1;
plateau = tau >= knots(2) + 0.20 * plateau_width ...
    & tau <= knots(3) - 0.20 * plateau_width;
capture = phase_id >= 3;

metrics = struct();
metrics.pass = false;
metrics.fail_reason = "";
metrics.exitflag = info.exitflag;
metrics.solve_time_ms = 1e3 * solve_time_s;
metrics.max_slack = info.max_slack;
metrics.equality_residual_inf = trajectory.constraint_residual_inf;
metrics.sampled_semantic_max_violation = trajectory.ineq_max_violation;
metrics.sampled_hard_max_violation = trajectory.hard_ineq_max_violation;
metrics.dense_semantic_max_violation = max(semantic_violation);
metrics.dense_hard_max_violation = max(hard_violation);
metrics.start_position_error_m = norm(sample.p(:, 1) - p0);
metrics.start_velocity_error_mps = norm(sample.v(:, 1) - v0);
metrics.start_acceleration_error_mps2 = norm(sample.a(:, 1) - a0);
metrics.start_jerk_error_mps3 = norm(sample.j(:, 1) - j0);
metrics.end_position_error_m = norm(sample.p(:, end) - pf);
metrics.end_velocity_error_mps = norm(sample.v(:, end) - vf);
metrics.end_acceleration_error_mps2 = norm(sample.a(:, end) - af);
metrics.end_jerk_error_mps3 = norm(sample.j(:, end) - jf);
metrics.height_profile_max_error_m = max(abs(height_m - height_ref));
metrics.max_gamma_deg = max(atan2d(height_rate_mps, max(vx_mps, 1e-9)));
metrics.min_late_vx_mps = min(vx_mps(late));
metrics.active_constraint_count = sum(constraints.active);
metrics.active_constraint_kinds = strjoin( ...
    unique(constraints.kind(constraints.active), 'stable'), ';');
metrics.boost_peak_height_rate_mps = max(height_rate_mps(boost));
metrics.plateau_peak_height_rate_mps = max(abs(height_rate_mps(plateau)));
metrics.plateau_height_gain_m = interp1(t, height_m, knots(3) * T) ...
    - interp1(t, height_m, knots(2) * T);
metrics.capture_peak_height_rate_mps = max(height_rate_mps(capture));
metrics.phase_shape_pass = metrics.boost_peak_height_rate_mps ...
        >= cfg.audit.boost_peak_height_rate_min_mps ...
    && metrics.plateau_peak_height_rate_mps ...
        <= cfg.audit.plateau_peak_height_rate_max_mps ...
    && metrics.plateau_height_gain_m ...
        <= cfg.audit.plateau_height_gain_max_m ...
    && metrics.capture_peak_height_rate_mps ...
        >= cfg.audit.capture_peak_height_rate_min_mps;

endpoint_errors = [metrics.start_position_error_m, ...
    metrics.start_velocity_error_mps, metrics.start_acceleration_error_mps2, ...
    metrics.start_jerk_error_mps3, metrics.end_position_error_m, ...
    metrics.end_velocity_error_mps, metrics.end_acceleration_error_mps2];
reasons = strings(0, 1);
if metrics.exitflag <= 0, reasons(end + 1) = "solver_exit"; end
if metrics.max_slack > cfg.constraints.slack_pass_tol
    reasons(end + 1) = "soft_slack";
end
if metrics.equality_residual_inf > cfg.audit.equality_residual_tolerance
    reasons(end + 1) = "equality_residual";
end
if metrics.sampled_semantic_max_violation ...
        > cfg.audit.sampled_semantic_violation_tolerance
    reasons(end + 1) = "sampled_semantic";
end
if metrics.sampled_hard_max_violation ...
        > cfg.audit.sampled_hard_violation_tolerance
    reasons(end + 1) = "sampled_hard";
end
if metrics.dense_semantic_max_violation ...
        > cfg.audit.dense_semantic_violation_tolerance
    reasons(end + 1) = "dense_semantic";
end
if metrics.dense_hard_max_violation ...
        > cfg.audit.dense_hard_violation_tolerance
    reasons(end + 1) = "dense_hard";
end
if max(endpoint_errors) > cfg.audit.endpoint_tolerance
    reasons(end + 1) = "endpoint";
end
if ~metrics.phase_shape_pass, reasons(end + 1) = "phase_shape"; end
metrics.fail_reason = strjoin(reasons, ';');
metrics.pass = isempty(reasons);
end
