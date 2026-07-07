%% analyze_current_trajectory_errors.m
% Summarize the current three-trajectory baseline:
% 1) offline constrained QP reference,
% 2) endpoint-fast / endpoint-fast-shaped KKT plans,
% 3) realtime closed-loop aircraft trajectory.

clear; clc;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);

compare_log = fullfile(gj_dir, 'results', 'compare_endpoint_fast', ...
    'compare_endpoint_fast_log.mat');
realtime_log = fullfile(gj_dir, 'results', 'takeoff_realtime_replan_shaped_20hz', ...
    'realtime_replan_shaped_log.mat');

out_dir = fullfile(gj_dir, 'results', 'trajectory_error_analysis');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

compare_data = load(compare_log);
realtime_data = load(realtime_log);

rows = [
    curve_error_row("endpoint_fast_vs_constrained", ...
        compare_data.t, compare_data.sample_constrained, compare_data.ref_constrained, ...
        compare_data.sample_fast, compare_data.ref_fast, compare_data.metrics)
    curve_error_row("endpoint_fast_shaped_vs_constrained", ...
        compare_data.t, compare_data.sample_constrained, compare_data.ref_constrained, ...
        compare_data.sample_fast_shaped, compare_data.ref_fast_shaped, compare_data.metrics)
    ];

curve_error_table = struct2table(rows);
writetable(curve_error_table, fullfile(out_dir, 'qp_kkt_curve_error_summary.csv'));

sim = realtime_data.sim;
metrics = realtime_data.metrics;
closedloop_table = struct2table(closedloop_summary(metrics, sim));
writetable(closedloop_table, fullfile(out_dir, 'realtime_closedloop_summary.csv'));

if isfield(sim, 'kkt_preview_x_ref_m') && isfield(sim, 'cmd_x_ref_m')
    realtime_ref_table = realtime_reference_error_table(compare_data, sim);
    writetable(realtime_ref_table, fullfile(out_dir, 'realtime_reference_error_summary.csv'));
    jump_table = realtime_reference_jump_table(sim);
    writetable(jump_table, fullfile(out_dir, 'realtime_reference_jump_diagnostics.csv'));
else
    realtime_ref_table = table();
    jump_table = table();
end

write_markdown_summary(fullfile(out_dir, 'current_trajectory_error_summary.md'), ...
    curve_error_table, closedloop_table, realtime_ref_table, jump_table);

disp(curve_error_table);
disp(closedloop_table);
if ~isempty(realtime_ref_table)
    disp(realtime_ref_table);
end
if ~isempty(jump_table)
    disp(jump_table);
end
fprintf('Saved: %s\n', fullfile(out_dir, 'qp_kkt_curve_error_summary.csv'));
fprintf('Saved: %s\n', fullfile(out_dir, 'realtime_closedloop_summary.csv'));
if ~isempty(realtime_ref_table)
    fprintf('Saved: %s\n', fullfile(out_dir, 'realtime_reference_error_summary.csv'));
    fprintf('Saved: %s\n', fullfile(out_dir, 'realtime_reference_jump_diagnostics.csv'));
end
fprintf('Saved: %s\n', fullfile(out_dir, 'current_trajectory_error_summary.md'));

function row = curve_error_row(name, t, sample_ref, ref_ref, sample_cmp, ref_cmp, metrics)
x_ref = sample_ref.p(1, :);
h_ref = -sample_ref.p(3, :);
x_cmp = sample_cmp.p(1, :);
h_cmp = -sample_cmp.p(3, :);

ex = x_cmp - x_ref;
eh = h_cmp - h_ref;
eVa = ref_cmp.Va_ref_mps - ref_ref.Va_ref_mps;
egamma = ref_cmp.gamma_deg - ref_ref.gamma_deg;
etheta = ref_cmp.theta_ref_deg - ref_ref.theta_ref_deg;

T = t(end);
late_idx = t >= 0.60 * T;

row = struct();
row.comparison = string(name);
row.rmse_x_m = rms_local(ex);
row.max_abs_x_m = max(abs(ex));
row.rmse_h_m = rms_local(eh);
row.max_abs_h_m = max(abs(eh));
row.rmse_Va_mps = rms_local(eVa);
row.max_abs_Va_mps = max(abs(eVa));
row.rmse_gamma_deg = rms_local(egamma);
row.max_abs_gamma_deg = max(abs(egamma));
row.rmse_theta_ref_deg = rms_local(etheta);
row.max_abs_theta_ref_deg = max(abs(etheta));
row.h_error_t50_m = interp1(t, eh, 0.50 * T);
row.h_error_t75_m = interp1(t, eh, 0.75 * T);
row.h_error_t80_m = interp1(t, eh, 0.80 * T);
row.max_abs_late_Va_error_mps = max(abs(eVa(late_idx)));
row.min_late_Va_error_mps = min(eVa(late_idx));
row.max_late_Va_error_mps = max(eVa(late_idx));

method_name = erase(string(name), "_vs_constrained");
method_idx = strcmp(string(metrics.method), method_name);
if any(method_idx)
    row.endpoint_pass = logical(metrics.endpoint_pass(method_idx));
    row.solve_time_s = metrics.solve_time_s(method_idx);
else
    row.endpoint_pass = false;
    row.solve_time_s = NaN;
end
end

function row = closedloop_summary(metrics, sim)
Va_err = sim.Va_mps - sim.Va_ref_mps;
theta_err = sim.theta_deg - sim.theta_ref_deg;
gamma_err = sim.gamma_deg - sim.gamma_ref_deg;

row = struct();
row.comparison = "aircraft_actual_realtime_closedloop";
row.tracking_success = logical(metrics.tracking_success);
row.final_x_error_m = metrics.final_x_error_m;
row.final_h_error_m = metrics.final_altitude_error_m;
row.final_Va_error_mps = metrics.final_Va_error_mps;
row.final_x_m = metrics.final_x_m;
row.final_h_m = metrics.final_h_m;
row.final_Va_mps = metrics.final_Va_mps;
row.h_at_x40_m = metrics.h_at_x40_m;
row.Va_at_x40_mps = metrics.Va_at_x40_mps;
row.min_Va_mps = metrics.min_Va_mps;
row.max_throttle = metrics.max_throttle;
row.max_pitch_moment_fraction = metrics.max_pitch_moment_fraction;
row.max_abs_elevon_deg = metrics.max_abs_elevon_deg;
row.validator_fail_count = metrics.validator_fail_count;
row.accept_count = metrics.accept_count;
row.reject_count = metrics.reject_count;
row.terminal_refine_count = metrics.terminal_refine_count;
row.rmse_Va_actual_vs_ref_mps = rms_local(Va_err);
row.max_abs_Va_actual_vs_ref_mps = max(abs(Va_err));
row.rmse_theta_actual_vs_ref_deg = rms_local(theta_err);
row.max_abs_theta_actual_vs_ref_deg = max(abs(theta_err));
row.rmse_gamma_actual_vs_ref_deg = rms_local(gamma_err);
row.max_abs_gamma_actual_vs_ref_deg = max(abs(gamma_err));
row.mean_planner_solve_time_s = metrics.mean_planner_solve_time_s;
row.max_planner_solve_time_s = metrics.max_planner_solve_time_s;
end

function rows = realtime_reference_error_table(compare_data, sim)
t_qp = compare_data.t(:);
x_qp = compare_data.sample_constrained.p(1, :).';
h_qp = -compare_data.sample_constrained.p(3, :).';
Va_qp = compare_data.ref_constrained.Va_ref_mps(:);

rows = [
    realtime_ref_error_row("raw_realtime_kkt_preview_vs_constrained", ...
        sim.t(:), sim.kkt_preview_x_ref_m(:), sim.kkt_preview_h_ref_m(:), ...
        sim.kkt_preview_Va_ref_mps(:), t_qp, x_qp, h_qp, Va_qp)
    realtime_ref_error_row("command_ref_vs_constrained", ...
        sim.t(:), sim.cmd_x_ref_m(:), sim.cmd_h_ref_m(:), ...
        sim.Va_ref_mps(:), t_qp, x_qp, h_qp, Va_qp)
    realtime_ref_error_row("actual_closedloop_vs_constrained", ...
        sim.t(:), sim.X(1, :).', sim.h_m(:), ...
        sim.Va_mps(:), t_qp, x_qp, h_qp, Va_qp)
    ];
rows = struct2table(rows);
end

function row = realtime_ref_error_row(name, t, x, h, Va, t_qp, x_qp, h_qp, Va_qp)
valid = isfinite(t) & isfinite(x) & isfinite(h) & isfinite(Va) & t <= max(t_qp) + 1e-9;
t = t(valid);
x = x(valid);
h = h(valid);
Va = Va(valid);
x_ref = interp1(t_qp, x_qp, t, 'linear', 'extrap');
h_ref = interp1(t_qp, h_qp, t, 'linear', 'extrap');
Va_ref = interp1(t_qp, Va_qp, t, 'linear', 'extrap');
ex = x - x_ref;
eh = h - h_ref;
eVa = Va - Va_ref;

row = struct();
row.comparison = string(name);
row.rmse_x_m = rms_local(ex);
row.max_abs_x_m = max(abs(ex));
row.rmse_h_m = rms_local(eh);
row.max_abs_h_m = max(abs(eh));
row.rmse_Va_mps = rms_local(eVa);
row.max_abs_Va_mps = max(abs(eVa));
row.error_x_t50_m = interp1(t, ex, 0.50 * max(t_qp), 'linear', 'extrap');
row.error_h_t50_m = interp1(t, eh, 0.50 * max(t_qp), 'linear', 'extrap');
row.error_x_t75_m = interp1(t, ex, 0.75 * max(t_qp), 'linear', 'extrap');
row.error_h_t75_m = interp1(t, eh, 0.75 * max(t_qp), 'linear', 'extrap');
end

function jump_table = realtime_reference_jump_table(sim)
dx_cmd = [0, diff(sim.cmd_x_ref_m)];
dh_cmd = [0, diff(sim.cmd_h_ref_m)];
dx_raw = [0, diff(sim.kkt_preview_x_ref_m)];
dh_raw = [0, diff(sim.kkt_preview_h_ref_m)];
jump_score = abs(dh_cmd) + 0.2 * abs(dx_cmd) + abs(dh_raw) + 0.2 * abs(dx_raw);
[score_sorted, idx] = maxk(jump_score, min(20, numel(jump_score)));

jump_table = table(idx(:), sim.t(idx).', ...
    sim.kkt_preview_x_ref_m(idx).', sim.kkt_preview_h_ref_m(idx).', ...
    sim.cmd_x_ref_m(idx).', sim.cmd_h_ref_m(idx).', ...
    sim.X(1, idx).', sim.h_m(idx).', sim.mode_id(idx).', ...
    sim.plan_accept(idx).', sim.plan_reject(idx).', sim.validator_fail(idx).', ...
    sim.fail_height_progress(idx).', sim.fail_h_upper(idx).', sim.fail_gamma(idx).', ...
    sim.fail_throttle(idx).', sim.fail_moment(idx).', sim.fail_monotonic(idx).', ...
    sim.replan_id(idx).', score_sorted(:), ...
    'VariableNames', {'idx', 't_s', 'raw_kkt_x_m', 'raw_kkt_h_m', ...
    'cmd_x_m', 'cmd_h_m', 'actual_x_m', 'actual_h_m', 'mode_id', ...
    'plan_accept', 'plan_reject', 'validator_fail', 'fail_height_progress', ...
    'fail_h_upper', 'fail_gamma', 'fail_throttle', 'fail_moment', ...
    'fail_monotonic', 'replan_id', 'jump_score'});
end

function value = rms_local(x)
x = x(:);
value = sqrt(mean(x .^ 2, 'omitnan'));
end

function write_markdown_summary(path, curve_table, closedloop_table, realtime_ref_table, jump_table)
fid = fopen(path, 'w');
cleanup = onCleanup(@() fclose(fid));

fprintf(fid, '# 当前模型下三条轨迹误差摘要\n\n');
fprintf(fid, '生成时间：2026-07-06\n\n');

fprintf(fid, '## 1. constrained QP vs fast endpoint KKT\n\n');
fprintf(fid, '| comparison | endpoint_pass | rmse_x_m | max_abs_x_m | rmse_h_m | max_abs_h_m | rmse_Va_mps | max_abs_Va_mps | solve_time_s |\n');
fprintf(fid, '|---|---:|---:|---:|---:|---:|---:|---:|---:|\n');
for i = 1:height(curve_table)
    fprintf(fid, '| %s | %d | %.4g | %.4g | %.4g | %.4g | %.4g | %.4g | %.4g |\n', ...
        curve_table.comparison(i), curve_table.endpoint_pass(i), ...
        curve_table.rmse_x_m(i), curve_table.max_abs_x_m(i), ...
        curve_table.rmse_h_m(i), curve_table.max_abs_h_m(i), ...
        curve_table.rmse_Va_mps(i), curve_table.max_abs_Va_mps(i), ...
        curve_table.solve_time_s(i));
end

fprintf(fid, '\n## 2. shaped KKT 相对 constrained QP 的关键偏差\n\n');
idx = find(curve_table.comparison == "endpoint_fast_shaped_vs_constrained", 1);
if ~isempty(idx)
    fprintf(fid, '- height error at 50%%/75%%/80%% time: %.4g / %.4g / %.4g m\n', ...
        curve_table.h_error_t50_m(idx), curve_table.h_error_t75_m(idx), ...
        curve_table.h_error_t80_m(idx));
    fprintf(fid, '- max absolute late Va error: %.4g m/s\n', ...
        curve_table.max_abs_late_Va_error_mps(idx));
    fprintf(fid, '- gamma RMSE / max abs: %.4g / %.4g deg\n', ...
        curve_table.rmse_gamma_deg(idx), curve_table.max_abs_gamma_deg(idx));
    fprintf(fid, '- theta reference RMSE / max abs: %.4g / %.4g deg\n', ...
        curve_table.rmse_theta_ref_deg(idx), curve_table.max_abs_theta_ref_deg(idx));
end

fprintf(fid, '\n## 3. 实时闭环第三条轨迹\n\n');
r = closedloop_table(1, :);
fprintf(fid, '| tracking_success | final_x_error_m | final_h_error_m | final_Va_error_mps | min_Va_mps | max_throttle | validator_fail_count |\n');
fprintf(fid, '|---:|---:|---:|---:|---:|---:|---:|\n');
fprintf(fid, '| %d | %.4g | %.4g | %.4g | %.4g | %.4g | %d |\n', ...
    r.tracking_success, r.final_x_error_m, r.final_h_error_m, ...
    r.final_Va_error_mps, r.min_Va_mps, r.max_throttle, ...
    r.validator_fail_count);

fprintf(fid, '\n## 4. 当前判断\n\n');
fprintf(fid, '当前模型下，endpoint-fast-shaped 仍能通过现有 endpoint 判据，但实时闭环第三条轨迹未通过严格 tracking_success。');
fprintf(fid, '主要越界项是最终 x/h/Va 误差略超过 0.5 阈值附近，同时 validator fail 和 reject 计数偏高。\n');

if ~isempty(realtime_ref_table)
    fprintf(fid, '\n## 5. 两种实时参考口径相对 constrained QP\n\n');
    fprintf(fid, '| comparison | rmse_x_m | max_abs_x_m | rmse_h_m | max_abs_h_m | rmse_Va_mps | max_abs_Va_mps |\n');
    fprintf(fid, '|---|---:|---:|---:|---:|---:|---:|\n');
    for i = 1:height(realtime_ref_table)
        fprintf(fid, '| %s | %.4g | %.4g | %.4g | %.4g | %.4g | %.4g |\n', ...
            realtime_ref_table.comparison(i), realtime_ref_table.rmse_x_m(i), ...
            realtime_ref_table.max_abs_x_m(i), realtime_ref_table.rmse_h_m(i), ...
            realtime_ref_table.max_abs_h_m(i), realtime_ref_table.rmse_Va_mps(i), ...
            realtime_ref_table.max_abs_Va_mps(i));
    end
end

if ~isempty(jump_table)
    fprintf(fid, '\n## 6. 最大参考跳变点\n\n');
    n_show = min(5, height(jump_table));
    fprintf(fid, '| t_s | mode_id | raw_kkt_h_m | cmd_h_m | raw_kkt_x_m | cmd_x_m | validator_fail | fail_height_progress | fail_moment | fail_monotonic |\n');
    fprintf(fid, '|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n');
    for i = 1:n_show
        fprintf(fid, '| %.3g | %d | %.4g | %.4g | %.4g | %.4g | %d | %d | %d | %d |\n', ...
            jump_table.t_s(i), jump_table.mode_id(i), jump_table.raw_kkt_h_m(i), ...
            jump_table.cmd_h_m(i), jump_table.raw_kkt_x_m(i), jump_table.cmd_x_m(i), ...
            jump_table.validator_fail(i), jump_table.fail_height_progress(i), ...
            jump_table.fail_moment(i), jump_table.fail_monotonic(i));
    end
    fprintf(fid, '\nmode_id: 1=NORMAL, 2=SAFETY_RECOVERY, 3=TASK_RECOVERY, 4=CAPTURE, 5=TERMINAL_REFINE.\n');
end
end
