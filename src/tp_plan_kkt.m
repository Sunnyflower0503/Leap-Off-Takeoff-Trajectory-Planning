function plan = tp_plan_kkt(qp_plan, template, cfg)
%TP_PLAN_KKT Reproduce an accepted QP plan with a reduced KKT system.
%
% The active template must be extracted from the same accepted QP plan.
% This one-shot reduction test does not run a plant or controller.

if nargin < 3 || isempty(cfg), cfg = qp_plan.config; end
if ~isstruct(qp_plan) || ~isfield(qp_plan, 'kind') ...
        || qp_plan.kind ~= "full-constrained-qp"
    error('TP:PlanKKT:BadPlan', 'qp_plan must come from tp_plan_qp.');
end
if ~isstruct(template) || ~isfield(template, 'entries')
    error('TP:PlanKKT:BadTemplate', ...
        'template must come from tp_extract_kkt_template.');
end
if isfield(template, 'request_name') ...
        && string(template.request_name) ~= string(qp_plan.request.name)
    error('TP:PlanKKT:TemplateMismatch', ...
        'The active template belongs to a different planning request.');
end

active_set = template;
active_set.require_nonempty = true;
active_set.rank_tolerance = cfg.kkt.rank_tolerance;
active_set.equality_tolerance = cfg.kkt.equality_residual;
active_set.hard_violation_tolerance = cfg.kkt.hard_violation;
active_set.soft_violation_tolerance = cfg.kkt.soft_violation;

request = qp_plan.request;
timer = tic;
[trajectory, exitflag, info] = gj_solve_min_snap_active_kkt( ...
    request.initial.p_ned_m, request.target.p_ned_m, ...
    request.duration_s, qp_plan.options, qp_plan.constraint_spec, active_set);
wall_time_s = toc(timer);
sample = gj_eval_traj(trajectory, qp_plan.sample.t);
metrics = compare_with_qp(qp_plan, sample, info, exitflag, wall_time_s, cfg);

plan = struct();
plan.kind = "active-set-kkt";
plan.version = cfg.version;
plan.request = request;
plan.config = cfg;
plan.constraint_spec = qp_plan.constraint_spec;
plan.template = template;
plan.trajectory = trajectory;
plan.sample = sample;
plan.info = info;
plan.metrics = metrics;
end

function metrics = compare_with_qp(qp_plan, sample, info, exitflag, ...
        wall_time_s, cfg)
qp_sample = qp_plan.sample;
position_error = vecnorm(sample.p - qp_sample.p, 2, 1);
velocity_error = vecnorm(sample.v - qp_sample.v, 2, 1);
acceleration_error = vecnorm(sample.a - qp_sample.a, 2, 1);
n_poly = size(qp_plan.info.polynomial_hessian, 1);
c_qp = qp_plan.info.solution(1:n_poly);
qp_objective = 0.5 * c_qp' * qp_plan.info.polynomial_hessian * c_qp ...
    + qp_plan.info.polynomial_linear' * c_qp;
objective_relative_error = abs(info.fval - qp_objective) ...
    / max(abs(qp_objective), eps);

metrics = struct();
metrics.pass = false;
metrics.exitflag = exitflag;
metrics.selected_constraint_count = info.selected_count;
metrics.selected_constraint_kinds = strjoin( ...
    string({info.selected.kind}), ';');
metrics.build_time_ms = 1e3 * info.build_time_s;
metrics.solve_time_ms = 1e3 * info.solve_time_s;
metrics.wall_time_ms = 1e3 * wall_time_s;
metrics.position_max_error_m = max(position_error);
metrics.position_rmse_m = sqrt(mean(position_error.^2));
metrics.velocity_max_error_mps = max(velocity_error);
metrics.acceleration_max_error_mps2 = max(acceleration_error);
metrics.objective_relative_error = objective_relative_error;
metrics.equality_residual_inf = info.equality_residual_inf;
metrics.hard_max_violation = info.max_hard_violation;
metrics.soft_max_violation = info.max_soft_violation;
metrics.kkt_rcond = info.kkt_rcond;
metrics.pass = exitflag > 0 && info.valid && info.selected_count > 0 ...
    && metrics.position_max_error_m <= cfg.kkt.position_max_error_m ...
    && metrics.velocity_max_error_mps <= cfg.kkt.velocity_max_error_mps ...
    && metrics.acceleration_max_error_mps2 ...
        <= cfg.kkt.acceleration_max_error_mps2 ...
    && metrics.objective_relative_error <= cfg.kkt.objective_relative_error ...
    && metrics.equality_residual_inf <= cfg.kkt.equality_residual ...
    && metrics.hard_max_violation <= cfg.kkt.hard_violation ...
    && metrics.soft_max_violation <= cfg.kkt.soft_violation;
end
