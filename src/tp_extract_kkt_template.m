function template = tp_extract_kkt_template(qp_plan, cfg)
%TP_EXTRACT_KKT_TEMPLATE Extract independent active rows from a QP plan.

if nargin < 2 || isempty(cfg)
    if isfield(qp_plan, 'config'), cfg = qp_plan.config; else, cfg = tp_default_config(); end
end
if ~isstruct(qp_plan) || ~isfield(qp_plan, 'kind') ...
        || qp_plan.kind ~= "full-constrained-qp"
    error('TP:ExtractKKT:BadPlan', ...
        'Input must be a plan returned by tp_plan_qp.');
end
if ~qp_plan.metrics.pass
    error('TP:ExtractKKT:QPNotAccepted', ...
        'Active rows cannot be frozen from a QP plan that failed its audit.');
end

template = gj_extract_active_kkt_template( ...
    qp_plan.constraints, qp_plan.info, qp_plan.request.duration_s, ...
    'MarginTolerance', cfg.kkt.margin_tolerance, ...
    'MultiplierTolerance', cfg.kkt.multiplier_tolerance, ...
    'RankTolerance', cfg.kkt.rank_tolerance);
template.planner_version = cfg.version;
template.request_name = qp_plan.request.name;
end
