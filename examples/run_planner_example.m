function result = run_planner_example(case_name, save_outputs)
%RUN_PLANNER_EXAMPLE Plan one case with full QP and reduced active KKT.

if nargin < 1 || strlength(string(case_name)) == 0, case_name = "50m"; end
if nargin < 2, save_outputs = false; end

repo_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_dir, 'src'), '-begin');
request = tp_default_request(case_name);
config = tp_default_config();

qp = tp_plan_qp(request, config);
if ~qp.metrics.pass
    error('TP:Example:QPFailed', 'Full QP failed: %s', qp.metrics.fail_reason);
end
template = tp_extract_kkt_template(qp, config);
kkt = tp_plan_kkt(qp, template, config);
if ~kkt.metrics.pass
    error('TP:Example:KKTFailed', ...
        'Reduced KKT did not reproduce the accepted QP.');
end

result = struct('request', request, 'config', config, ...
    'qp', qp, 'template', template, 'kkt', kkt, 'output_dir', "");
fprintf(['%s: QP PASS (%.1f ms), KKT PASS (%.3f ms), ' ...
    'max position difference %.4g m\n'], request.name, ...
    qp.metrics.solve_time_ms, kkt.metrics.solve_time_ms, ...
    kkt.metrics.position_max_error_m);

if save_outputs
    stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    output_dir = fullfile(repo_dir, 'outputs', ...
        sprintf('%s_%s', char(request.name), stamp));
    mkdir(output_dir);
    qp_dir = fullfile(output_dir, 'full_qp');
    kkt_dir = fullfile(output_dir, 'fast_kkt');
    tp_export_plan(qp, qp_dir);
    tp_export_plan(kkt, kkt_dir);
    result.output_dir = string(output_dir);
    save(fullfile(output_dir, 'planner_result.mat'), 'result');
    fprintf('Saved: %s\n', output_dir);
end
end
