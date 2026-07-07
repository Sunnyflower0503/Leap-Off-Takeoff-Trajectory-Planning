function traj = gj_solve_min_snap(waypoints, t_breaks, opts)
%GJ_SOLVE_MIN_SNAP Solve fixed-time piecewise minimum-snap polynomials.
%
% waypoints: n_wp x dim positions at break points.
% t_breaks:  1 x n_wp strictly increasing time stamps.
% opts fields:
%   v_start, a_start, j_start: 1 x dim, default zeros
%   v_end,   a_end,   j_end:   1 x dim, default zeros
%   coeff_regularization: small positive scalar, default 1e-6
%
% The solver uses 7th-order polynomial pieces and minimizes the integral
% of squared snap subject to waypoint and C3 continuity constraints.

if nargin < 3
    opts = struct();
end

waypoints = double(waypoints);
if size(waypoints, 1) < 2
    error('gj_solve_min_snap:BadWaypoints', 'At least two waypoints are required.');
end

t_breaks = double(t_breaks(:)');
if numel(t_breaks) ~= size(waypoints, 1)
    error('gj_solve_min_snap:BadTime', 't_breaks must have one entry per waypoint.');
end
if any(diff(t_breaks) <= 0)
    error('gj_solve_min_snap:BadTime', 't_breaks must be strictly increasing.');
end

n_wp = size(waypoints, 1);  % 路点数
n_seg = n_wp - 1;           % 段数
dim = size(waypoints, 2);   % 纬度
order = 7;                  % 7 次多项式
n_coef = order + 1;         % 8 个系数
durations = diff(t_breaks); % 每段时长

% 获取起点和重点的速度，加速度，加加速度参数
v_start = get_vec(opts, 'v_start', dim);
a_start = get_vec(opts, 'a_start', dim);
j_start = get_vec(opts, 'j_start', dim);
v_end = get_vec(opts, 'v_end', dim);
a_end = get_vec(opts, 'a_end', dim);
j_end = get_vec(opts, 'j_end', dim);
coeff_regularization = get_scalar(opts, 'coeff_regularization', 1e-6);      % 正则化系数

Q = build_snap_cost(n_seg, n_coef, durations);      % 构建代价矩阵 Q，最小 snap
[A_base, row_meta] = build_constraint_matrix(n_seg, n_coef, durations);     % 构建约束矩阵 A
n_var = n_seg * n_coef;
n_con = size(A_base, 1);

coeff = zeros(n_coef, dim, n_seg);
residual = zeros(1, dim);
for d = 1:dim
    b = build_rhs(waypoints(:, d), v_start(d), a_start(d), j_start(d), ...
        v_end(d), a_end(d), j_end(d), row_meta);

    H = Q + coeff_regularization * eye(n_var);
    KKT = [H, A_base'; A_base, zeros(n_con)];
    rhs = [zeros(n_var, 1); b];
    sol = KKT \ rhs;
    c = sol(1:n_var);
    residual(d) = norm(A_base * c - b, inf);
    for s = 1:n_seg
        idx = segment_indices(s, n_coef);
        coeff(:, d, s) = c(idx);
    end
end

traj = struct();
traj.type = 'minimum_snap_7th_order';
traj.t_breaks = t_breaks;
traj.durations = durations;
traj.waypoints = waypoints;
traj.order = order;
traj.coeff = coeff;
traj.dim = dim;
traj.constraint_residual_inf = residual;
traj.notes = 'Fixed-time minimum-snap polynomial. Coefficients use local segment time tau.';
end

function v = get_vec(opts, name, dim)
if isfield(opts, name)
    v = double(opts.(name));
    v = v(:)';
    if numel(v) ~= dim
        error('gj_solve_min_snap:BadOption', '%s must have %d entries.', name, dim);
    end
else
    v = zeros(1, dim);
end
end

function value = get_scalar(opts, name, default_value)
if isfield(opts, name)
    value = double(opts.(name));
else
    value = default_value;
end
end

function Q = build_snap_cost(n_seg, n_coef, durations)
n_var = n_seg * n_coef;
Q = zeros(n_var, n_var);
for s = 1:n_seg
    T = durations(s);
    idx = segment_indices(s, n_coef);
    Qs = zeros(n_coef, n_coef);
    for i = 4:n_coef-1
        ci = deriv_coeff(i, 4);
        for j = 4:n_coef-1
            cj = deriv_coeff(j, 4);
            power = i + j - 7;
            Qs(i + 1, j + 1) = ci * cj * T^power / power;
        end
    end
    Q(idx, idx) = Qs;
end
end

function [A, row_meta] = build_constraint_matrix(n_seg, n_coef, durations)
n_var = n_seg * n_coef;
rows = {};
row_meta = {};

% Position constraints at every segment boundary.
for s = 1:n_seg
    rows{end+1} = constraint_row(n_var, n_coef, s, 0, 0, 1); %#ok<AGROW>
    row_meta{end+1} = struct('kind', 'pos_start', 'seg', s); %#ok<AGROW>
    rows{end+1} = constraint_row(n_var, n_coef, s, durations(s), 0, 1); %#ok<AGROW>
    row_meta{end+1} = struct('kind', 'pos_end', 'seg', s); %#ok<AGROW>
end

% C1-C3 continuity at internal knots.
for s = 1:n_seg-1
    for r = 1:3
        row = constraint_row(n_var, n_coef, s, durations(s), r, 1) ...
            - constraint_row(n_var, n_coef, s + 1, 0, r, 1);
        rows{end+1} = row; %#ok<AGROW>
        row_meta{end+1} = struct('kind', 'continuity', 'seg', s, 'deriv', r); %#ok<AGROW>
    end
end

% Endpoint derivative constraints.
for r = 1:3
    rows{end+1} = constraint_row(n_var, n_coef, 1, 0, r, 1); %#ok<AGROW>
    row_meta{end+1} = struct('kind', 'start_deriv', 'deriv', r); %#ok<AGROW>
end
for r = 1:3
    rows{end+1} = constraint_row(n_var, n_coef, n_seg, durations(end), r, 1); %#ok<AGROW>
    row_meta{end+1} = struct('kind', 'end_deriv', 'deriv', r); %#ok<AGROW>
end

A = vertcat(rows{:});
end

function b = build_rhs(wp, v0, a0, j0, vf, af, jf, row_meta)
b = zeros(numel(row_meta), 1);
for i = 1:numel(row_meta)
    m = row_meta{i};
    switch m.kind
        case 'pos_start'
            b(i) = wp(m.seg);
        case 'pos_end'
            b(i) = wp(m.seg + 1);
        case 'continuity'
            b(i) = 0;
        case 'start_deriv'
            vals = [v0, a0, j0];
            b(i) = vals(m.deriv);
        case 'end_deriv'
            vals = [vf, af, jf];
            b(i) = vals(m.deriv);
        otherwise
            error('gj_solve_min_snap:Internal', 'Unknown constraint kind.');
    end
end
end

function row = constraint_row(n_var, n_coef, seg, tau, deriv, scale)
row = zeros(1, n_var);
idx = segment_indices(seg, n_coef);
for k = deriv:n_coef-1
    row(idx(k + 1)) = scale * deriv_coeff(k, deriv) * tau^(k - deriv);
end
end

function idx = segment_indices(seg, n_coef)
first = (seg - 1) * n_coef + 1;
idx = first:(first + n_coef - 1);
end

function c = deriv_coeff(power, deriv)
if deriv == 0
    c = 1;
else
    c = factorial(power) / factorial(power - deriv);
end
end
