function problem = gj_build_min_snap_qp(p0, pf, T, opts, ineq_spec)
%GJ_BUILD_MIN_SNAP_QP Assemble the polynomial and sampled-constraint QP.
%
% This function is the shared numerical contract between the offline full
% QP and the reduced Phase-2 active-set KKT solver.  Coefficients are in
% physical segment time, stacked as [x; y; z].

if nargin < 4 || isempty(opts)
    opts = struct();
end
if nargin < 5 || isempty(ineq_spec)
    ineq_spec = struct();
end

p0 = double(p0(:)');
pf = double(pf(:)');
T = double(T);
if numel(p0) ~= 3 || numel(pf) ~= 3
    error('GJ:MinSnapQP:BadPosition', 'p0 and pf must be 1x3 NED vectors.');
end
if ~(isfinite(T) && T > 0)
    error('GJ:MinSnapQP:BadTime', 'T must be positive.');
end

dim = 3;
order = round(get_scalar_alias(opts, {'poly_order', 'order'}, 9));
if order < 7
    error('GJ:MinSnapQP:BadOrder', ...
        'Polynomial order must be at least 7 for minimum-snap constraints.');
end
n_coef = order + 1;
n_poly = dim * n_coef;

v0 = get_vec_alias(opts, {'v0', 'v_start'}, dim);
a0 = get_vec_alias(opts, {'a0', 'a_start'}, dim);
j0 = get_vec_alias(opts, {'j0', 'j_start'}, dim);
vf = get_vec_alias(opts, {'vf', 'v_end'}, dim);
af = get_vec_alias(opts, {'af', 'a_end'}, dim);
jf = get_vec_alias(opts, {'jf', 'j_end'}, dim);
coeff_regularization = get_scalar(opts, 'coeff_regularization', 1e-8);
enforce_end_accel = get_bool(opts, 'enforce_end_accel', false);
enforce_end_jerk = get_bool(opts, 'enforce_end_jerk', false);
end_accel_weight = get_scalar(opts, 'end_accel_weight', 20.0);
end_jerk_weight = get_scalar(opts, 'end_jerk_weight', 0.2);

spec = default_ineq_spec(ineq_spec, -pf(3));
Q1 = build_snap_cost(n_coef, T);
Q_snap = blkdiag(Q1, Q1, Q1);
Hc = Q_snap + coeff_regularization * eye(n_poly);
[Aeq, beq] = build_endpoint_equalities(n_coef, T, p0, pf, ...
    v0, a0, j0, vf, af, jf, enforce_end_accel, enforce_end_jerk);
[Hc, fc] = add_soft_endpoint_derivative_cost(Hc, zeros(n_poly, 1), ...
    n_coef, T, af, jf, end_accel_weight, end_jerk_weight);
[Hc, fc] = add_height_profile_cost(Hc, fc, n_coef, T, spec);
[G_soft, h_soft, G_hard, h_hard, ineq_meta] = ...
    build_ineq_constraints(n_coef, T, spec);

problem = struct();
problem.p0 = p0;
problem.pf = pf;
problem.T = T;
problem.dim = dim;
problem.order = order;
problem.n_coef = n_coef;
problem.n_poly = n_poly;
problem.H = Hc;
problem.f = fc;
problem.Q_snap = Q_snap;
problem.Aeq = Aeq;
problem.beq = beq;
problem.G_soft = G_soft;
problem.h_soft = h_soft;
problem.G_hard = G_hard;
problem.h_hard = h_hard;
problem.ineq_meta = ineq_meta;
problem.spec = spec;
end

function spec = default_ineq_spec(user, h_f_m)
spec = struct();
spec.n_check = get_scalar(user, 'n_check', 120);
spec.h_start_m = get_scalar(user, 'h_start_m', 0);
spec.h_f_m = get_scalar(user, 'h_f_m', h_f_m);
spec.h_shape_p = get_scalar(user, 'h_shape_p', 0.7);
spec.h_upper_margin = get_scalar(user, 'h_upper_margin', 0.25);
spec.h_upper_progress_enable = get_bool(user, 'h_upper_progress_enable', false);
spec.h_upper_progress_tau = get_scalar(user, 'h_upper_progress_tau', 0.8);
spec.h_upper_progress_ratio = get_scalar(user, 'h_upper_progress_ratio', 0.9);
spec.h_upper_progress_power = get_scalar(user, 'h_upper_progress_power', 0.7);
spec.gamma_max_deg = get_scalar(user, 'gamma_max_deg', 65);
spec.x_monotonic = get_bool(user, 'x_monotonic', true);
spec.h_monotonic = get_bool(user, 'h_monotonic', true);
spec.monotonic_velocity = get_bool(user, 'monotonic_velocity', true);
spec.ax_min_initial = get_scalar(user, 'ax_min_initial', 0);
spec.ax_min_frac = get_scalar(user, 'ax_min_frac', 0.3);
spec.vx_min_late = get_scalar(user, 'vx_min_late', 0);
spec.vx_min_late_start_frac = get_scalar(user, 'vx_min_late_start_frac', 0.6);
spec.slack_weight = get_scalar(user, 'slack_weight', 1e5);
spec.constraint_tolerance = get_scalar(user, 'constraint_tolerance', 1e-8);
spec.optimality_tolerance = get_scalar(user, 'optimality_tolerance', 1e-8);
spec.max_iterations = get_scalar(user, 'max_iterations', 1000);
spec.slack_pass_tol = get_scalar(user, 'slack_pass_tol', 1e-4);
spec.phase_height_profile_enable = get_bool(user, ...
    'phase_height_profile_enable', false);
spec.phase_height_tau = get_vec(user, 'phase_height_tau', [0, 0.42, 0.64, 1]);
spec.phase_height_ratio = get_vec(user, 'phase_height_ratio', [0, 0.66, 0.69, 1]);
spec.phase_height_corridor_m = get_scalar(user, 'phase_height_corridor_m', 0.45);
spec.phase_height_tracking_weight = get_scalar(user, ...
    'phase_height_tracking_weight', 0);
spec.phase_height_rate_tracking_weight = get_scalar(user, ...
    'phase_height_rate_tracking_weight', 0);
spec.phase_height_tracking_samples = max(3, round(get_scalar(user, ...
    'phase_height_tracking_samples', 80)));
spec.phase_height_tau_offset = get_scalar(user, 'phase_height_tau_offset', 0);
spec.phase_height_tau_scale = get_scalar(user, 'phase_height_tau_scale', 1);
spec.phase_height_origin_m = get_scalar(user, 'phase_height_origin_m', spec.h_start_m);
spec.phase_height_total_delta_m = get_scalar(user, ...
    'phase_height_total_delta_m', max(spec.h_f_m - spec.phase_height_origin_m, 0));
spec.n_check = max(3, round(spec.n_check));
end

function [Aeq, beq] = build_endpoint_equalities(n_coef, T, p0, pf, ...
        v0, a0, j0, vf, af, jf, enforce_end_accel, enforce_end_jerk)
rows = {};
rhs = [];
for d = 1:3
    rows{end + 1} = full_row(d, n_coef, 0, 0); %#ok<AGROW>
    rhs(end + 1, 1) = p0(d); %#ok<AGROW>
    rows{end + 1} = full_row(d, n_coef, T, 0); %#ok<AGROW>
    rhs(end + 1, 1) = pf(d); %#ok<AGROW>
    rows{end + 1} = full_row(d, n_coef, 0, 1); %#ok<AGROW>
    rhs(end + 1, 1) = v0(d); %#ok<AGROW>
    rows{end + 1} = full_row(d, n_coef, 0, 2); %#ok<AGROW>
    rhs(end + 1, 1) = a0(d); %#ok<AGROW>
    rows{end + 1} = full_row(d, n_coef, 0, 3); %#ok<AGROW>
    rhs(end + 1, 1) = j0(d); %#ok<AGROW>
    rows{end + 1} = full_row(d, n_coef, T, 1); %#ok<AGROW>
    rhs(end + 1, 1) = vf(d); %#ok<AGROW>
    if enforce_end_accel
        rows{end + 1} = full_row(d, n_coef, T, 2); %#ok<AGROW>
        rhs(end + 1, 1) = af(d); %#ok<AGROW>
    end
    if enforce_end_jerk
        rows{end + 1} = full_row(d, n_coef, T, 3); %#ok<AGROW>
        rhs(end + 1, 1) = jf(d); %#ok<AGROW>
    end
end
Aeq = vertcat(rows{:});
beq = rhs;
end

function [H, f] = add_height_profile_cost(H, f, n_coef, T, spec)
if ~spec.phase_height_profile_enable
    return;
end
w_h = spec.phase_height_tracking_weight;
w_v = spec.phase_height_rate_tracking_weight;
if w_h <= 0 && w_v <= 0
    return;
end
tau = linspace(0, 1, spec.phase_height_tracking_samples + 2);
tau = tau(2:end - 1);
[h_ref, ~, ~, h_rate_ref] = gj_takeoff_height_schedule( ...
    tau, spec.h_start_m, spec.h_f_m, spec, T);
for k = 1:numel(tau)
    t = tau(k) * T;
    if w_h > 0
        row = -full_row(3, n_coef, t, 0);
        H = H + 2 * w_h * (row' * row);
        f = f - 2 * w_h * h_ref(k) * row';
    end
    if w_v > 0
        row = -full_row(3, n_coef, t, 1);
        H = H + 2 * w_v * (row' * row);
        f = f - 2 * w_v * h_rate_ref(k) * row';
    end
end
end

function [H, f] = add_soft_endpoint_derivative_cost(H, f, n_coef, T, ...
        af, jf, accel_weight, jerk_weight)
for d = 1:3
    if accel_weight > 0
        r = full_row(d, n_coef, T, 2);
        H = H + 2 * accel_weight * (r' * r);
        f = f - 2 * accel_weight * af(d) * r';
    end
    if jerk_weight > 0
        r = full_row(d, n_coef, T, 3);
        H = H + 2 * jerk_weight * (r' * r);
        f = f - 2 * jerk_weight * jf(d) * r';
    end
end
end

function [G_soft, h_soft, G_hard, h_hard, meta] = ...
        build_ineq_constraints(n_coef, T, spec)
soft_rows = {};
h_soft = [];
hard_rows = {};
h_hard = [];
soft_meta = {};
hard_meta = {};
N = spec.n_check;
gamma_tan = tand(spec.gamma_max_deg);

for k = 1:(N - 1)
    t = (k / N) * T;
    tau = t / T;
    h_lower = height_lower_bound(spec, tau);
    h_upper = height_upper_bound(spec, tau);
    soft_rows{end + 1} = full_row(3, n_coef, t, 0); %#ok<AGROW>
    h_soft(end + 1, 1) = -h_lower; %#ok<AGROW>
    soft_meta{end + 1} = struct('kind', 'height_lower', 't', t); %#ok<AGROW>
    soft_rows{end + 1} = -full_row(3, n_coef, t, 0); %#ok<AGROW>
    h_soft(end + 1, 1) = h_upper; %#ok<AGROW>
    soft_meta{end + 1} = struct('kind', 'height_upper', 't', t); %#ok<AGROW>
    hard_rows{end + 1} = -full_row(3, n_coef, t, 1) ...
        - gamma_tan * full_row(1, n_coef, t, 1); %#ok<AGROW>
    h_hard(end + 1, 1) = 0; %#ok<AGROW>
    hard_meta{end + 1} = struct('kind', 'gamma_limit', 't', t); %#ok<AGROW>
    if t <= spec.ax_min_frac * T + eps
        soft_rows{end + 1} = -full_row(1, n_coef, t, 2); %#ok<AGROW>
        h_soft(end + 1, 1) = -spec.ax_min_initial; %#ok<AGROW>
        soft_meta{end + 1} = struct('kind', 'initial_ax_min', 't', t); %#ok<AGROW>
    end
end

for k = 0:(N - 1)
    t0 = (k / N) * T;
    t1 = ((k + 1) / N) * T;
    if spec.x_monotonic
        hard_rows{end + 1} = full_row(1, n_coef, t0, 0) ...
            - full_row(1, n_coef, t1, 0); %#ok<AGROW>
        h_hard(end + 1, 1) = 0; %#ok<AGROW>
        hard_meta{end + 1} = struct('kind', 'x_monotonic', 't', t0); %#ok<AGROW>
    end
    if spec.h_monotonic
        hard_rows{end + 1} = full_row(3, n_coef, t1, 0) ...
            - full_row(3, n_coef, t0, 0); %#ok<AGROW>
        h_hard(end + 1, 1) = 0; %#ok<AGROW>
        hard_meta{end + 1} = struct('kind', 'height_monotonic', 't', t0); %#ok<AGROW>
    end
end

if spec.monotonic_velocity
    for k = 0:N
        t = (k / N) * T;
        if spec.x_monotonic
            hard_rows{end + 1} = -full_row(1, n_coef, t, 1); %#ok<AGROW>
            h_hard(end + 1, 1) = 0; %#ok<AGROW>
            hard_meta{end + 1} = struct('kind', 'vx_nonnegative', 't', t); %#ok<AGROW>
        end
        if spec.h_monotonic
            hard_rows{end + 1} = full_row(3, n_coef, t, 1); %#ok<AGROW>
            h_hard(end + 1, 1) = 0; %#ok<AGROW>
            hard_meta{end + 1} = struct('kind', 'height_rate_nonnegative', 't', t); %#ok<AGROW>
        end
    end
end

if spec.vx_min_late > 0
    late_start_t = spec.vx_min_late_start_frac * T;
    for k = 0:N
        t = (k / N) * T;
        if t >= late_start_t - eps
            hard_rows{end + 1} = -full_row(1, n_coef, t, 1); %#ok<AGROW>
            h_hard(end + 1, 1) = -spec.vx_min_late; %#ok<AGROW>
            hard_meta{end + 1} = struct('kind', 'late_vx_min', 't', t); %#ok<AGROW>
        end
    end
end

G_soft = vertcat(soft_rows{:});
if isempty(hard_rows)
    G_hard = zeros(0, 3 * n_coef);
else
    G_hard = vertcat(hard_rows{:});
end
meta = struct('soft', {soft_meta}, 'hard', {hard_meta});
end

function h_lower = height_lower_bound(spec, tau)
if spec.phase_height_profile_enable
    [~, h_lower] = gj_takeoff_height_schedule( ...
        tau, spec.h_start_m, spec.h_f_m, spec, 1);
    return;
end
h_lower = spec.h_start_m + max(spec.h_f_m - spec.h_start_m, 0) ...
    * tau^spec.h_shape_p;
end

function h_upper = height_upper_bound(spec, tau)
if spec.phase_height_profile_enable
    [~, ~, h_upper] = gj_takeoff_height_schedule( ...
        tau, spec.h_start_m, spec.h_f_m, spec, 1);
    return;
end
terminal_upper = spec.h_f_m + spec.h_upper_margin;
if ~spec.h_upper_progress_enable
    h_upper = terminal_upper;
    return;
end
tau_gate = min(max(spec.h_upper_progress_tau, 1e-3), 0.999);
ratio_gate = min(max(spec.h_upper_progress_ratio, 0.05), 1.0);
power = max(spec.h_upper_progress_power, 0.05);
if tau <= tau_gate
    ratio = ratio_gate * (tau / tau_gate)^power;
else
    s = (tau - tau_gate) / (1 - tau_gate);
    ratio = ratio_gate + (1 - ratio_gate) * s;
end
h_upper = min(terminal_upper, spec.h_start_m ...
    + max(spec.h_f_m - spec.h_start_m, 0) * ratio);
end

function Q = build_snap_cost(n_coef, T)
Q = zeros(n_coef, n_coef);
for i = 4:n_coef - 1
    ci = deriv_coeff(i, 4);
    for j = 4:n_coef - 1
        cj = deriv_coeff(j, 4);
        power = i + j - 7;
        Q(i + 1, j + 1) = ci * cj * T^power / power;
    end
end
end

function row = full_row(dim_idx, n_coef, t, deriv)
row = zeros(1, 3 * n_coef);
first = (dim_idx - 1) * n_coef + 1;
idx = first:(first + n_coef - 1);
for k = deriv:n_coef - 1
    row(idx(k + 1)) = deriv_coeff(k, deriv) * t^(k - deriv);
end
end

function v = get_vec_alias(opts, names, dim)
v = [];
for k = 1:numel(names)
    if isfield(opts, names{k})
        v = double(opts.(names{k}));
        break;
    end
end
if isempty(v), v = zeros(1, dim); end
v = v(:)';
if numel(v) ~= dim
    error('GJ:MinSnapQP:BadOption', 'Vector option must have %d entries.', dim);
end
end

function value = get_scalar(s, name, default_value)
if isfield(s, name), value = double(s.(name)); else, value = default_value; end
end

function value = get_vec(s, name, default_value)
if isfield(s, name), value = double(s.(name)); else, value = default_value; end
value = value(:)';
end

function value = get_scalar_alias(s, names, default_value)
value = default_value;
for k = 1:numel(names)
    if isfield(s, names{k}), value = double(s.(names{k})); return; end
end
end

function value = get_bool(s, name, default_value)
if isfield(s, name), value = logical(s.(name)); else, value = default_value; end
end

function c = deriv_coeff(power, deriv)
if deriv == 0, c = 1; else, c = factorial(power) / factorial(power - deriv); end
end
