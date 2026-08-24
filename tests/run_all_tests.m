function summary = run_all_tests()
%RUN_ALL_TESTS Standalone planner regression for the frozen nominal cases.

repo_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_dir, 'src'), '-begin');
addpath(fullfile(repo_dir, 'examples'), '-begin');

assert(~exist(fullfile(repo_dir, 'model'), 'dir') ...
    && ~exist(fullfile(repo_dir, 'controller'), 'dir'), ...
    'The standalone repository contains a model/controller directory.');
assert(isempty(dir(fullfile(repo_dir, '**', '*.slx'))) ...
    && isempty(dir(fullfile(repo_dir, '**', '*.mdl'))), ...
    'The standalone repository contains Simulink model files.');

case_names = ["40m"; "50m"];
rows = repmat(struct('case_name', "", 'qp_pass', false, ...
    'kkt_pass', false, 'qp_solve_ms', NaN, 'kkt_solve_ms', NaN, ...
    'kkt_position_max_error_m', NaN, 'max_slack', NaN, ...
    'boost_peak_height_rate_mps', NaN, ...
    'plateau_height_gain_m', NaN, ...
    'capture_peak_height_rate_mps', NaN), numel(case_names), 1);

for k = 1:numel(case_names)
    result = run_planner_example(case_names(k), false);
    qp = result.qp;
    kkt = result.kkt;
    assert(qp.metrics.pass && qp.metrics.phase_shape_pass, ...
        'Full-QP acceptance failed for %s.', case_names(k));
    assert(kkt.metrics.pass, 'Active-KKT acceptance failed for %s.', case_names(k));
    assert(qp.metrics.end_position_error_m <= 1e-6 ...
        && qp.metrics.end_velocity_error_mps <= 1e-6 ...
        && qp.metrics.end_acceleration_error_mps2 <= 1e-6, ...
        'Endpoint contract failed for %s.', case_names(k));
    assert(kkt.metrics.position_max_error_m <= result.config.kkt.position_max_error_m, ...
        'KKT position error exceeded its frozen gate for %s.', case_names(k));

    rows(k).case_name = result.request.name;
    rows(k).qp_pass = qp.metrics.pass;
    rows(k).kkt_pass = kkt.metrics.pass;
    rows(k).qp_solve_ms = qp.metrics.solve_time_ms;
    rows(k).kkt_solve_ms = kkt.metrics.solve_time_ms;
    rows(k).kkt_position_max_error_m = kkt.metrics.position_max_error_m;
    rows(k).max_slack = qp.metrics.max_slack;
    rows(k).boost_peak_height_rate_mps = ...
        qp.metrics.boost_peak_height_rate_mps;
    rows(k).plateau_height_gain_m = qp.metrics.plateau_height_gain_m;
    rows(k).capture_peak_height_rate_mps = ...
        qp.metrics.capture_peak_height_rate_mps;
end

summary = struct2table(rows);
fprintf('run_all_tests: PASS\n');
disp(summary);
end
