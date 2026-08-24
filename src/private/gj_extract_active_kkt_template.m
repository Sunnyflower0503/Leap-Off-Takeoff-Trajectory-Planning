function template = gj_extract_active_kkt_template(constraints, info, total_time_s, varargin)
%GJ_EXTRACT_ACTIVE_KKT_TEMPLATE Reduce a full-QP active set to independent rows.

ip = inputParser();
ip.addParameter('MarginTolerance', 1e-5, ...
    @(x) isnumeric(x) && isscalar(x) && x >= 0);
ip.addParameter('MultiplierTolerance', 1e-3, ...
    @(x) isnumeric(x) && isscalar(x) && x >= 0);
ip.addParameter('RankTolerance', 1e-9, ...
    @(x) isnumeric(x) && isscalar(x) && x > 0);
ip.parse(varargin{:});
opt = ip.Results;

required = {'endpoint_matrix', 'soft_matrix', 'soft_rhs', ...
    'hard_matrix', 'hard_rhs', 'n_soft_constraints'};
if ~all(isfield(info, required))
    error('GJ:ActiveKKT:MissingQPAssembly', ...
        'The full-QP result does not export the Phase-2 assembly matrices.');
end
if ~(istable(constraints) && height(constraints) ...
        == numel(info.qp_inequality_margin))
    error('GJ:ActiveKKT:BadConstraintAudit', ...
        'Constraint audit rows must match the full-QP inequality rows.');
end

candidate = constraints.qp_margin <= opt.MarginTolerance ...
    & constraints.multiplier >= opt.MultiplierTolerance;
candidate_idx = find(candidate);
[~, order] = sort(constraints.multiplier(candidate_idx), 'descend');
candidate_idx = candidate_idx(order);

n_coef = size(info.endpoint_matrix, 2) / 3;
scale_inv = diag(1 ./ repmat(total_time_s .^ (0:n_coef - 1), 1, 3));
A = info.endpoint_matrix;
A_scaled = A * scale_inv;
entries = repmat(empty_entry(), 0, 1);
diagnostics = repmat(empty_diagnostic(), numel(candidate_idx), 1);

for k = 1:numel(candidate_idx)
    idx = candidate_idx(k);
    [row, rhs] = source_row(info, idx);
    diagnostics(k).source_index = idx;
    diagnostics(k).constraint_class = string(constraints.constraint_class(idx));
    diagnostics(k).kind = string(constraints.kind(idx));
    diagnostics(k).time_s = constraints.time_s(idx);
    diagnostics(k).multiplier = constraints.multiplier(idx);
    diagnostics(k).margin = constraints.qp_margin(idx);
    row_scaled = row * scale_inv;
    independent = rank([A_scaled; row_scaled], opt.RankTolerance) ...
        > rank(A_scaled, opt.RankTolerance);
    diagnostics(k).selected = independent;
    if independent
        entry = empty_entry();
        entry.constraint_class = string(constraints.constraint_class(idx));
        entry.kind = string(constraints.kind(idx));
        entry.source_index = idx;
        entry.source_time_s = constraints.time_s(idx);
        entry.time_ratio = constraints.time_s(idx) / total_time_s;
        entry.source_rhs = rhs;
        entry.source_multiplier = constraints.multiplier(idx);
        entries(end + 1, 1) = entry; %#ok<AGROW>
        A = [A; row]; %#ok<AGROW>
        A_scaled = [A_scaled; row_scaled]; %#ok<AGROW>
    else
        diagnostics(k).reason = "linearly_dependent_on_endpoint_or_selected_rows";
    end
end

template = struct();
template.version = 'phase2-active-kkt-v1';
template.reference_total_time_s = total_time_s;
template.margin_tolerance = opt.MarginTolerance;
template.multiplier_tolerance = opt.MultiplierTolerance;
template.rank_tolerance = opt.RankTolerance;
template.entries = entries;
template.diagnostics = diagnostics;
template.candidate_count = numel(candidate_idx);
template.selected_count = numel(entries);
template.selected_kinds = string({entries.kind});
end

function [row, rhs] = source_row(info, idx)
if idx <= info.n_soft_constraints
    row = info.soft_matrix(idx, :);
    rhs = info.soft_rhs(idx);
else
    hard_idx = idx - info.n_soft_constraints;
    row = info.hard_matrix(hard_idx, :);
    rhs = info.hard_rhs(hard_idx);
end
end

function entry = empty_entry()
entry = struct('constraint_class', "", 'kind', "", ...
    'source_index', NaN, 'source_time_s', NaN, 'time_ratio', NaN, ...
    'source_rhs', NaN, 'source_multiplier', NaN);
end

function diagnostic = empty_diagnostic()
diagnostic = struct('source_index', NaN, 'constraint_class', "", ...
    'kind', "", 'time_s', NaN, 'multiplier', NaN, 'margin', NaN, ...
    'selected', false, 'reason', "");
end
