function [traj, exitflag, info] = gj_solve_min_snap_constrained(p0, pf, T, opts, ineq_spec)
%GJ_SOLVE_MIN_SNAP_CONSTRAINED Endpoint minimum-snap with sampled inequalities.
%
% The trajectory is a single configurable-order polynomial segment in NED.
% The decision vector stacks all polynomial coefficients as [x; y; z; slack].
% Sampled path constraints are softened by nonnegative slack variables so a
% sweep can rank near-feasible cases instead of failing hard.

if nargin < 4
    opts = struct();
end
if nargin < 5
    ineq_spec = struct();
end

if exist('quadprog', 'file') ~= 2
    error('gj_solve_min_snap_constrained:MissingQuadprog', ...
        'quadprog is required. Install/enable Optimization Toolbox.');
end

problem = gj_build_min_snap_qp(p0, pf, T, opts, ineq_spec);
p0 = problem.p0;
pf = problem.pf;
T = problem.T;
dim = problem.dim;
order = problem.order;
n_coef = problem.n_coef;
n_poly = problem.n_poly;
Hc = problem.H;
fc = problem.f;
Q_snap = problem.Q_snap;
Aeq = problem.Aeq;
beq = problem.beq;
G_soft = problem.G_soft;
h_soft = problem.h_soft;
G_hard = problem.G_hard;
h_hard = problem.h_hard;
ineq_meta = problem.ineq_meta;
spec = problem.spec;
qp_algorithm = get_char(opts, 'qp_algorithm', 'interior-point-convex');
if isfield(opts, 'x0')
    x0 = double(opts.x0(:));
else
    x0 = [];
end

n_soft = size(G_soft, 1);
n_var = n_poly + n_soft;
H = blkdiag(Hc, 2 * spec.slack_weight * eye(n_soft));
f = [fc; zeros(n_soft, 1)];
A = [G_soft, -eye(n_soft); G_hard, zeros(size(G_hard, 1), n_soft)];
b = [h_soft; h_hard];
Aeq_full = [Aeq, zeros(size(Aeq, 1), n_soft)];
lb = [-inf(n_poly, 1); zeros(n_soft, 1)];
ub = [];
if ~isempty(x0) && numel(x0) ~= n_var
    x0 = [];
end
if isempty(x0) && strcmpi(qp_algorithm, 'active-set')
    x0 = zeros(n_var, 1);
end

qp_opts = optimoptions('quadprog', 'Display', 'off', ...
    'Algorithm', qp_algorithm, ...
    'MaxIterations', spec.max_iterations, ...
    'ConstraintTolerance', spec.constraint_tolerance, ...
    'OptimalityTolerance', spec.optimality_tolerance);

[sol, fval, exitflag, output, lambda] = quadprog( ...
    H, f, A, b, Aeq_full, beq, lb, ub, x0, qp_opts);
if isempty(sol)
    sol = nan(n_var, 1);
end

c = sol(1:n_poly);
slack = sol(n_poly + 1:end);
coeff = zeros(n_coef, dim, 1);
for d = 1:dim
    idx = dim_indices(d, n_coef);
    coeff(:, d, 1) = c(idx);
end

traj = struct();
traj.type = sprintf('minimum_snap_%dth_order_constrained', order);
traj.t_breaks = [0, T];
traj.durations = T;
traj.waypoints = [p0; pf];
traj.order = order;
traj.coeff = coeff;
traj.dim = dim;
traj.constraint_residual_inf = norm(Aeq * c - beq, inf);
traj.ineq_max_violation = max([G_soft * c - h_soft; G_hard * c - h_hard]);
traj.hard_ineq_max_violation = max(G_hard * c - h_hard);
traj.ineq_slack_l1 = sum(slack, 'omitnan');
traj.notes = 'Single-segment constrained minimum-snap polynomial. Coefficients use local segment time tau.';

info = struct();
info.fval = fval;
info.output = output;
info.slack = slack;
info.max_slack = max(slack, [], 'omitnan');
info.slack_l1 = sum(slack, 'omitnan');
info.snap_cost = c' * Q_snap * c;
info.ineq_meta = ineq_meta;
info.spec = spec;
info.solution = sol;
info.qp_algorithm = qp_algorithm;
info.lambda = lambda;
info.soft_constraint_margin = h_soft - G_soft * c;
info.hard_constraint_margin = h_hard - G_hard * c;
info.qp_inequality_margin = b - A * sol;
if isstruct(lambda) && isfield(lambda, 'ineqlin')
    info.qp_inequality_multiplier = lambda.ineqlin;
else
    info.qp_inequality_multiplier = nan(size(b));
end
info.n_soft_constraints = n_soft;
% Export the polynomial-only quadratic program so Phase 2 can reproduce
% the full-QP optimum with a reduced equality-constrained KKT system.  The
% slack-augmented matrices remain private to this solver; active-KKT only
% consumes physical trajectory coefficients and semantic inequalities.
info.polynomial_hessian = Hc;
info.polynomial_linear = fc;
info.endpoint_matrix = Aeq;
info.endpoint_rhs = beq;
info.soft_matrix = G_soft;
info.soft_rhs = h_soft;
info.hard_matrix = G_hard;
info.hard_rhs = h_hard;
end

function idx = dim_indices(dim_idx, n_coef)
first = (dim_idx - 1) * n_coef + 1;
idx = first:(first + n_coef - 1);
end

function value = get_char(opts, name, default_value)
if isfield(opts, name)
    value = char(opts.(name));
else
    value = default_value;
end
end
