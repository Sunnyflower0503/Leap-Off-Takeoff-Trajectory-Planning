function traj = gj_solve_min_snap_endpoint_fast(p0, pf, T, opts)
%GJ_SOLVE_MIN_SNAP_ENDPOINT_FAST Fast single-segment 9th-order minimum-snap.
%
% This is the realtime-oriented equality-constrained kernel. It keeps the
% polynomial order at 9, enforces current endpoint p/v/a/j and terminal
% p/v/a/j. A cached normalized-time KKT coefficient map keeps runtime work
% to constraint scaling, matrix multiply, and time scaling.

if nargin < 4
    opts = struct();
end

p0 = double(p0(:)');
pf = double(pf(:)');
T = double(T);
dim = 3;
order = get_scalar(opts, 'poly_order', 9);
order = round(order);
if order ~= 9
    error('gj_solve_min_snap_endpoint_fast:BadOrder', ...
        'Fast endpoint solver currently expects poly_order = 9.');
end
if numel(p0) ~= dim || numel(pf) ~= dim
    error('gj_solve_min_snap_endpoint_fast:BadPosition', 'p0 and pf must be 1x3 vectors.');
end
if ~(isfinite(T) && T > 0)
    error('gj_solve_min_snap_endpoint_fast:BadTime', 'T must be positive.');
end

n_coef = order + 1;
v0 = get_vec_alias(opts, {'v0', 'v_start'}, dim);
a0 = get_vec_alias(opts, {'a0', 'a_start'}, dim);
j0 = get_vec_alias(opts, {'j0', 'j_start'}, dim);
vf = get_vec_alias(opts, {'vf', 'v_end'}, dim);
af = get_vec_alias(opts, {'af', 'a_end'}, dim);
jf = get_vec_alias(opts, {'jf', 'j_end'}, dim);
coeff_regularization = get_scalar(opts, 'coeff_regularization', 1e-9);

coeff = zeros(n_coef, dim, 1);
coeff_tau = zeros(n_coef, dim);
residual = zeros(1, dim);
map = normalized_endpoint_map(n_coef, coeff_regularization);
time_scale = T .^ (0:order)';
A_tau = endpoint_constraint_matrix(n_coef, 1);
for d = 1:dim
    b_tau = [p0(d); pf(d); ...
        T * v0(d); T^2 * a0(d); T^3 * j0(d); ...
        T * vf(d); T^2 * af(d); T^3 * jf(d)];
    d_tau = map * b_tau;
    coeff_tau(:, d) = d_tau;
    coeff(:, d, 1) = d_tau ./ time_scale;
    residual(d) = norm(A_tau * d_tau - b_tau, inf);
end

traj = struct();
traj.type = 'minimum_snap_9th_order_fast_endpoint';
traj.t_breaks = [0, T];
traj.durations = T;
traj.waypoints = [p0; pf];
traj.order = order;
traj.coeff = coeff;
traj.coeff_tau = coeff_tau;
traj.dim = dim;
traj.constraint_residual_inf = residual;
traj.ineq_max_violation = NaN;
traj.hard_ineq_max_violation = NaN;
traj.ineq_slack_l1 = NaN;
traj.notes = 'Fast 9th-order normalized endpoint minimum-snap KKT map without online inequality QP.';
end

function map = normalized_endpoint_map(n_coef, coeff_regularization)
persistent cache_n_coef cache_reg cache_map
if ~isempty(cache_map) && cache_n_coef == n_coef && cache_reg == coeff_regularization
    map = cache_map;
    return;
end

Q = build_snap_cost(n_coef, 1) + coeff_regularization * eye(n_coef);
A = endpoint_constraint_matrix(n_coef, 1);
n_con = size(A, 1);
KKT = [Q, A'; A, zeros(n_con)];
rhs_map = [zeros(n_coef, n_con); eye(n_con)];
sol_map = KKT \ rhs_map;
map = sol_map(1:n_coef, :);

cache_n_coef = n_coef;
cache_reg = coeff_regularization;
cache_map = map;
end

function A = endpoint_constraint_matrix(n_coef, T)
rows = {
    basis_row(n_coef, 0, 0)
    basis_row(n_coef, T, 0)
    basis_row(n_coef, 0, 1)
    basis_row(n_coef, 0, 2)
    basis_row(n_coef, 0, 3)
    basis_row(n_coef, T, 1)
    basis_row(n_coef, T, 2)
    basis_row(n_coef, T, 3)
    };
A = vertcat(rows{:});
end

function row = basis_row(n_coef, tau, deriv)
row = zeros(1, n_coef);
for k = deriv:n_coef-1
    row(k + 1) = deriv_coeff(k, deriv) * tau^(k - deriv);
end
end

function Q = build_snap_cost(n_coef, T)
Q = zeros(n_coef, n_coef);
for i = 4:n_coef-1
    ci = deriv_coeff(i, 4);
    for j = 4:n_coef-1
        cj = deriv_coeff(j, 4);
        power = i + j - 7;
        Q(i + 1, j + 1) = ci * cj * T^power / power;
    end
end
end

function v = get_vec_alias(opts, names, dim)
v = [];
for i = 1:numel(names)
    if isfield(opts, names{i})
        v = double(opts.(names{i}));
        break;
    end
end
if isempty(v)
    v = zeros(1, dim);
end
v = v(:)';
if numel(v) ~= dim
    error('gj_solve_min_snap_endpoint_fast:BadOption', 'Vector option must have %d entries.', dim);
end
end

function value = get_scalar(opts, name, default_value)
if isfield(opts, name)
    value = double(opts.(name));
else
    value = default_value;
end
end

function c = deriv_coeff(power, deriv)
if deriv == 0
    c = 1;
else
    c = factorial(power) / factorial(power - deriv);
end
end
