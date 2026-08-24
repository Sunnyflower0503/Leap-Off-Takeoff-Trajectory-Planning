function [traj, exitflag, info] = gj_solve_min_snap_active_kkt( ...
        p0, pf, T, opts, ineq_spec, active_set)
%GJ_SOLVE_MIN_SNAP_ACTIVE_KKT Solve a reduced active-constraint KKT system.
%
% The objective and endpoint equalities are identical to the Phase-1 QP.
% Only independent inequalities extracted from the reference QP are imposed
% as equalities.  The result is then checked against every sampled semantic
% inequality; callers may fall back to the full QP when info.valid is false.

if nargin < 4 || isempty(opts), opts = struct(); end
if nargin < 5 || isempty(ineq_spec), ineq_spec = struct(); end
if nargin < 6 || isempty(active_set)
    active_set = struct('entries', repmat(empty_entry(), 0, 1));
end

t_build = tic;
problem = gj_build_min_snap_qp(p0, pf, T, opts, ineq_spec);
A = problem.Aeq;
b = problem.beq;
n_coef = problem.n_coef;
scale = repmat(T .^ (0:n_coef - 1), 1, 3);
scale_inv = diag(1 ./ scale);
A_scaled = A * scale_inv;
rank_tolerance = get_scalar(active_set, 'rank_tolerance', 1e-9);
entries = get_entries(active_set);
selected = repmat(empty_selected(), 0, 1);
dropped = repmat(empty_selected(), 0, 1);

for k = 1:numel(entries)
    entry = entries(k);
    if isfield(entry, 'local_time_s') && isfinite(entry.local_time_s)
        t_active = entry.local_time_s;
    else
        t_active = entry.time_ratio * T;
    end
    t_active = min(max(t_active, 0), T);
    [row, rhs] = semantic_row(entry.kind, t_active, problem);
    row_scaled = row * scale_inv;
    item = make_selected(entry, t_active, rhs);
    if rank([A_scaled; row_scaled], rank_tolerance) ...
            > rank(A_scaled, rank_tolerance)
        A = [A; row]; %#ok<AGROW>
        b = [b; rhs]; %#ok<AGROW>
        A_scaled = [A_scaled; row_scaled]; %#ok<AGROW>
        selected(end + 1, 1) = item; %#ok<AGROW>
    else
        item.reason = "linearly_dependent";
        dropped(end + 1, 1) = item; %#ok<AGROW>
    end
end
build_time_s = toc(t_build);

t_solve = tic;
H_scaled = scale_inv' * problem.H * scale_inv;
f_scaled = scale_inv' * problem.f;
K = [H_scaled, A_scaled'; A_scaled, zeros(size(A_scaled, 1))];
rhs_kkt = [-f_scaled; b];
kkt_rcond = rcond(K);
if kkt_rcond < 1e-14
    solution_scaled = lsqminnorm(K, rhs_kkt, 1e-12);
else
    solution_scaled = K \ rhs_kkt;
end
solve_time_s = toc(t_solve);
d = solution_scaled(1:problem.n_poly);
c = scale_inv * d;
dual = solution_scaled(problem.n_poly + 1:end);

coeff = zeros(n_coef, problem.dim, 1);
for axis = 1:problem.dim
    idx = (axis - 1) * n_coef + (1:n_coef);
    coeff(:, axis, 1) = c(idx);
end

eq_residual = norm(problem.Aeq * c - problem.beq, inf);
active_residual = norm(A * c - b, inf);
soft_violation = problem.G_soft * c - problem.h_soft;
hard_violation = problem.G_hard * c - problem.h_hard;
max_soft_violation = max_or_zero(soft_violation);
max_hard_violation = max_or_zero(hard_violation);
soft_tolerance = get_scalar(active_set, 'soft_violation_tolerance', ...
    problem.spec.slack_pass_tol);
hard_tolerance = get_scalar(active_set, 'hard_violation_tolerance', 1e-6);
equality_tolerance = get_scalar(active_set, 'equality_tolerance', 1e-6);
finite_solution = all(isfinite(solution_scaled));
require_nonempty = get_bool(active_set, 'require_nonempty', false);
valid = finite_solution && eq_residual <= equality_tolerance ...
    && active_residual <= equality_tolerance ...
    && max_soft_violation <= soft_tolerance ...
    && max_hard_violation <= hard_tolerance ...
    && (~require_nonempty || ~isempty(selected));
exitflag = double(valid);

traj = struct();
traj.type = sprintf('minimum_snap_%dth_order_active_kkt', problem.order);
traj.t_breaks = [0, T];
traj.durations = T;
traj.waypoints = [problem.p0; problem.pf];
traj.order = problem.order;
traj.coeff = coeff;
traj.dim = problem.dim;
traj.constraint_residual_inf = eq_residual;
traj.ineq_max_violation = max(max_soft_violation, max_hard_violation);
traj.hard_ineq_max_violation = max_hard_violation;
traj.ineq_slack_l1 = sum(max(soft_violation, 0));
traj.notes = ['Phase-2 reduced active-set KKT; coefficients use local ' ...
    'physical segment time.'];

info = struct();
info.algorithm = 'active-kkt';
info.valid = valid;
info.exitflag = exitflag;
info.fval = 0.5 * c' * problem.H * c + problem.f' * c;
info.snap_cost = c' * problem.Q_snap * c;
info.solution = c;
info.scaled_solution = d;
info.dual = dual;
info.selected = selected;
info.dropped = dropped;
info.selected_count = numel(selected);
info.active_constraint_residual_inf = active_residual;
info.equality_residual_inf = eq_residual;
info.soft_constraint_violation = soft_violation;
info.hard_constraint_violation = hard_violation;
info.max_soft_violation = max_soft_violation;
info.max_hard_violation = max_hard_violation;
info.max_slack = max(max(soft_violation, 0), [], 'omitnan');
info.slack_l1 = sum(max(soft_violation, 0), 'omitnan');
info.kkt_rcond = kkt_rcond;
info.build_time_s = build_time_s;
info.solve_time_s = solve_time_s;
info.problem = problem;
end

function [row, rhs] = semantic_row(kind, t, problem)
kind = string(kind);
n = problem.n_coef;
spec = problem.spec;
tau = t / problem.T;
switch kind
    case "height_lower"
        row = full_row(3, n, t, 0);
        rhs = -height_lower_bound(spec, tau);
    case "height_upper"
        row = -full_row(3, n, t, 0);
        rhs = height_upper_bound(spec, tau);
    case "gamma_limit"
        row = -full_row(3, n, t, 1) ...
            - tand(spec.gamma_max_deg) * full_row(1, n, t, 1);
        rhs = 0;
    case "initial_ax_min"
        row = -full_row(1, n, t, 2);
        rhs = -spec.ax_min_initial;
    case "x_monotonic"
        t1 = min(t + problem.T / spec.n_check, problem.T);
        row = full_row(1, n, t, 0) - full_row(1, n, t1, 0);
        rhs = 0;
    case "height_monotonic"
        t1 = min(t + problem.T / spec.n_check, problem.T);
        row = full_row(3, n, t1, 0) - full_row(3, n, t, 0);
        rhs = 0;
    case "vx_nonnegative"
        row = -full_row(1, n, t, 1);
        rhs = 0;
    case "height_rate_nonnegative"
        row = full_row(3, n, t, 1);
        rhs = 0;
    case "late_vx_min"
        row = -full_row(1, n, t, 1);
        rhs = -spec.vx_min_late;
    otherwise
        error('GJ:ActiveKKT:UnsupportedConstraint', ...
            'Unsupported active constraint kind: %s', kind);
end
end

function row = full_row(axis, n_coef, t, deriv)
row = zeros(1, 3 * n_coef);
idx = (axis - 1) * n_coef + (1:n_coef);
for power = deriv:n_coef - 1
    row(idx(power + 1)) = derivative_coefficient(power, deriv) ...
        * t^(power - deriv);
end
end

function value = derivative_coefficient(power, deriv)
if deriv == 0, value = 1; else, value = factorial(power) / factorial(power - deriv); end
end

function value = height_lower_bound(spec, tau)
if isfield(spec, 'phase_height_profile_enable') && spec.phase_height_profile_enable
    [~, value] = gj_takeoff_height_schedule( ...
        tau, spec.h_start_m, spec.h_f_m, spec, 1);
    return;
end
value = spec.h_start_m + max(spec.h_f_m - spec.h_start_m, 0) ...
    * tau^spec.h_shape_p;
end

function value = height_upper_bound(spec, tau)
if isfield(spec, 'phase_height_profile_enable') && spec.phase_height_profile_enable
    [~, ~, value] = gj_takeoff_height_schedule( ...
        tau, spec.h_start_m, spec.h_f_m, spec, 1);
    return;
end
terminal = spec.h_f_m + spec.h_upper_margin;
if ~spec.h_upper_progress_enable, value = terminal; return; end
gate = min(max(spec.h_upper_progress_tau, 1e-3), 0.999);
ratio_gate = min(max(spec.h_upper_progress_ratio, 0.05), 1.0);
power = max(spec.h_upper_progress_power, 0.05);
if tau <= gate
    ratio = ratio_gate * (tau / gate)^power;
else
    s = (tau - gate) / (1 - gate);
    ratio = ratio_gate + (1 - ratio_gate) * s;
end
value = min(terminal, spec.h_start_m ...
    + max(spec.h_f_m - spec.h_start_m, 0) * ratio);
end

function entries = get_entries(active_set)
if isfield(active_set, 'entries'), entries = active_set.entries; else, entries = active_set; end
if isempty(entries), entries = repmat(empty_entry(), 0, 1); end
end

function item = make_selected(entry, local_time_s, rhs)
item = empty_selected();
item.kind = string(entry.kind);
item.local_time_s = local_time_s;
item.rhs = rhs;
if isfield(entry, 'source_time_s'), item.source_time_s = entry.source_time_s; end
if isfield(entry, 'source_multiplier'), item.source_multiplier = entry.source_multiplier; end
end

function item = empty_selected()
item = struct('kind', "", 'local_time_s', NaN, 'rhs', NaN, ...
    'source_time_s', NaN, 'source_multiplier', NaN, 'reason', "");
end

function entry = empty_entry()
entry = struct('kind', "", 'time_ratio', NaN);
end

function value = get_scalar(s, name, default_value)
if isfield(s, name), value = double(s.(name)); else, value = default_value; end
end

function value = get_bool(s, name, default_value)
if isfield(s, name), value = logical(s.(name)); else, value = default_value; end
end

function value = max_or_zero(values)
if isempty(values), value = 0; else, value = max([values(:); 0]); end
end
