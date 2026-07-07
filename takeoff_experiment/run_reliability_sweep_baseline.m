%% run_reliability_sweep_baseline.m
% Single-variable reliability sweep around the frozen realtime baseline.
%
% This script does not change solver, jump-phase, or state-machine tuning.
% It only overrides one terminal condition at a time and calls
% run_realtime_replan_closedloop_shaped for each case.

if exist('GJ_SWEEP_RESULT_NAME', 'var') && ~isempty(GJ_SWEEP_RESULT_NAME)
    sweep_result_name = char(GJ_SWEEP_RESULT_NAME);
else
    sweep_result_name = 'reliability_sweep_baseline';
end
if exist('GJ_SWEEP_TIME_MODE', 'var') && ~isempty(GJ_SWEEP_TIME_MODE)
    sweep_time_mode = char(GJ_SWEEP_TIME_MODE);
else
    sweep_time_mode = 'fixedT';
end
clearvars -except sweep_result_name sweep_time_mode;
clc; close all;

sweep_this_dir = fileparts(mfilename('fullpath'));
sweep_gj_dir = fileparts(sweep_this_dir);
sweep_out_dir = fullfile(sweep_gj_dir, 'results', sweep_result_name);
sweep_case_root = fullfile(sweep_out_dir, 'cases');
sweep_fig_dir = fullfile(sweep_out_dir, 'figures');
v3_root_dir = fullfile(sweep_gj_dir, 'results', 'reliability_sweep_normalized_v3');
if ~exist(sweep_case_root, 'dir')
    mkdir(sweep_case_root);
end
if ~exist(sweep_fig_dir, 'dir')
    mkdir(sweep_fig_dir);
end

baseline = struct('xf', 40, 'hf', 10, 'Vf', 10, 'axf', 2, 'ahf', 0);
if contains(sweep_result_name, 'reliability_sweep_normalized_v3') && ~exist(v3_root_dir, 'dir')
    mkdir(v3_root_dir);
end
if contains(sweep_result_name, 'reliability_sweep_normalized_v3')
    write_signed_failure_table(fullfile(sweep_gj_dir, 'results', ...
        'reliability_sweep_normalized_v2', 'reliability_sweep_summary.csv'), ...
        fullfile(v3_root_dir, 'v2_signed_failure_table.csv'));
end
groups = {
    struct('name', 'xf',  'values', [35, 40, 45])
    struct('name', 'hf',  'values', [8, 10, 12])
    struct('name', 'Vf',  'values', [9, 10, 11])
    struct('name', 'axf', 'values', [0, 1, 2, 3])
    struct('name', 'ahf', 'values', [-1, 0, 1])
    };

case_records = struct([]);
case_sims = struct();
case_metrics = struct();
case_targets = struct();
case_idx = 0;

for g = 1:numel(groups)
    group = groups{g};
    for v = 1:numel(group.values)
        case_idx = case_idx + 1;
        target_case = baseline;
        target_case.(group.name) = group.values(v);
        target_case.T_task = task_time_for_case(target_case, sweep_time_mode);
        case_id = sprintf('%s_%g', group.name, group.values(v));
        case_id = strrep(case_id, '-', 'm');
        case_dir = fullfile(sweep_case_root, case_id);
        if ~exist(case_dir, 'dir')
            mkdir(case_dir);
        end

        fprintf('\n===== Reliability sweep case %02d/%02d: %s = %.3g =====\n', ...
            case_idx, count_cases(groups), group.name, group.values(v));
        fprintf('Time mode: %s, T_task %.3f s\n', sweep_time_mode, target_case.T_task);

        GJ_REALTIME_SWEEP_MODE = true; %#ok<NASGU>
        GJ_REALTIME_TARGET_OVERRIDE = target_case; %#ok<NASGU>
        GJ_REALTIME_OUT_DIR = case_dir; %#ok<NASGU>
        run(fullfile(sweep_this_dir, 'run_realtime_replan_closedloop_shaped.m'));

        sim = GJ_REALTIME_LAST_SIM;
        metrics = GJ_REALTIME_LAST_METRICS;
        close all;

        record = summarize_case(case_id, group.name, group.values(v), target_case, sim, metrics);
        case_records = [case_records; record]; %#ok<AGROW>
        case_sims.(case_id) = sim;
        case_metrics.(case_id) = metrics;
        case_targets.(case_id) = target_case;
        save(fullfile(case_dir, 'case_summary.mat'), 'target_case', 'sim', 'metrics', 'record');
    end
end

summary_table = struct2table(case_records);
writetable(summary_table, fullfile(sweep_out_dir, 'reliability_sweep_summary.csv'));
write_signed_failure_table(fullfile(sweep_out_dir, 'reliability_sweep_summary.csv'), ...
    fullfile(sweep_out_dir, 'signed_failure_table.csv'));
save(fullfile(sweep_out_dir, 'reliability_sweep_workspace.mat'), ...
    'baseline', 'groups', 'sweep_time_mode', 'summary_table', 'case_sims', 'case_metrics', 'case_targets');

baseline_summary_path = fullfile(sweep_gj_dir, 'results', ...
    'reliability_sweep_baseline', 'reliability_sweep_summary.csv');
if ~strcmp(sweep_result_name, 'reliability_sweep_baseline') && exist(baseline_summary_path, 'file')
    before_after_table = make_before_after_table(readtable(baseline_summary_path), summary_table);
    writetable(before_after_table, fullfile(sweep_out_dir, 'before_after_pass_table.csv'));
else
    before_after_table = table();
end
version_pass_table = make_version_pass_table(sweep_gj_dir, sweep_result_name, summary_table);
if ~isempty(version_pass_table)
    writetable(version_pass_table, fullfile(sweep_out_dir, 'version_pass_table.csv'));
end

for g = 1:numel(groups)
    plot_group_tracking(groups{g}, case_sims, case_targets, sweep_fig_dir);
    plot_group_metric_summary(groups{g}, summary_table, sweep_fig_dir);
end

disp(summary_table(:, {'case_id', 'var_name', 'var_value', 'success', ...
    'final_x_err', 'final_h_err', 'final_Va_err', 'min_Va', 'failure_reason'}));
if ~isempty(before_after_table)
    fprintf('\n===== Before/after pass table =====\n');
    disp(before_after_table);
end
if ~isempty(version_pass_table)
    fprintf('\n===== Baseline / normalized_v1 / current pass table =====\n');
    disp(version_pass_table);
end
fprintf('\nSaved summary: %s\n', fullfile(sweep_out_dir, 'reliability_sweep_summary.csv'));
fprintf('Saved figures to: %s\n', sweep_fig_dir);

function n = count_cases(groups)
n = 0;
for i = 1:numel(groups)
    n = n + numel(groups{i}.values);
end
end

function T_task = task_time_for_case(target, sweep_time_mode)
if strcmpi(sweep_time_mode, 'adaptiveT')
    T_task = 5.0 * (target.xf / 40.0)^0.8 * (target.hf / 10.0)^0.2;
else
    T_task = 5.0;
end
end

function record = summarize_case(case_id, var_name, var_value, target, sim, metrics)
dt = median(diff(sim.t));
sat_mask = any(sim.main_u >= 0.999, 1) ...
    | any(abs(sim.elevon_deg) >= 29.9, 1) ...
    | sim.pitch_moment_fraction >= 0.999;
sat_duration = sum(sat_mask) * dt;
pass_threshold = 0.5;
throttle_threshold = 0.95;
pass = abs(metrics.final_x_error_m) < pass_threshold ...
    && abs(metrics.final_altitude_error_m) < pass_threshold ...
    && abs(metrics.final_Va_error_mps) < pass_threshold ...
    && metrics.min_Va_mps > 8.0 ...
    && metrics.max_throttle <= throttle_threshold;

record = struct();
record.case_id = string(case_id);
record.var_name = string(var_name);
record.var_value = var_value;
record.xf = target.xf;
record.hf = target.hf;
record.Vf = target.Vf;
record.axf = target.axf;
record.ahf = target.ahf;
record.T_task = target.T_task;
record.success = pass;
record.final_x_err = metrics.final_x_error_m;
record.final_h_err = metrics.final_altitude_error_m;
record.final_Va_err = metrics.final_Va_error_mps;
record.final_x_over_xf = metrics.final_x_over_xf;
record.final_h_over_hf = metrics.final_h_over_hf;
record.h_at_xf = metrics.h_at_xf_m;
record.Va_at_xf = metrics.Va_at_xf_mps;
record.min_Va = metrics.min_Va_mps;
record.max_theta_err = metrics.max_theta_error_deg;
record.max_throttle = metrics.max_throttle;
record.max_pitch_moment_frac = metrics.max_pitch_moment_fraction;
record.max_elevon = metrics.max_abs_elevon_deg;
record.sat_duration = sat_duration;
record.saturation_duration = sat_duration;
record.terminal_refine_start_time = metrics.terminal_refine_start_time_s;
record.scheduler_task_type = string(metrics.scheduler_task_type);
record.scheduler_Rx = metrics.scheduler_Rx;
record.scheduler_Rh = metrics.scheduler_Rh;
record.scheduler_slope = metrics.scheduler_slope;
record.progress_lag_count = metrics.progress_lag_count;
record.progress_ahead_count = metrics.progress_ahead_count;
record.height_lead_count = metrics.height_lead_count;
record.normal_count = metrics.normal_count;
record.task_recovery_count = metrics.task_recovery_count;
record.safety_recovery_count = metrics.safety_recovery_count;
record.terminal_refine_count = metrics.terminal_refine_count;
record.capture_count = metrics.capture_count;
record.reject_count = metrics.reject_count;
record.failure_reason = failure_reason(record, pass_threshold, throttle_threshold);
end

function reason = failure_reason(record, pass_threshold, throttle_threshold)
reasons = strings(0, 1);
if abs(record.final_x_err) >= pass_threshold
    reasons(end + 1) = "x_err";
end
if abs(record.final_h_err) >= pass_threshold
    reasons(end + 1) = "h_err";
end
if abs(record.final_Va_err) >= pass_threshold
    reasons(end + 1) = "Va_err";
end
if record.min_Va <= 8.0
    reasons(end + 1) = "min_Va";
end
if record.max_throttle > throttle_threshold
    reasons(end + 1) = "max_throttle";
end
if isempty(reasons)
    reason = "PASS";
else
    reason = strjoin(reasons, "+");
end
end

function T = make_before_after_table(before, after)
[~, ia, ib] = intersect(string(before.case_id), string(after.case_id), 'stable');
T = table();
T.case_id = string(before.case_id(ia));
T.var_name = string(after.var_name(ib));
T.var_value = after.var_value(ib);
T.before_success = logical(before.success(ia));
T.after_success = logical(after.success(ib));
T.before_failure_reason = string(before.failure_reason(ia));
T.after_failure_reason = string(after.failure_reason(ib));
T.before_final_x_err = before.final_x_err(ia);
T.after_final_x_err = after.final_x_err(ib);
T.before_final_h_err = before.final_h_err(ia);
T.after_final_h_err = after.final_h_err(ib);
T.before_final_Va_err = before.final_Va_err(ia);
T.after_final_Va_err = after.final_Va_err(ib);
T.before_min_Va = before.min_Va(ia);
T.after_min_Va = after.min_Va(ib);
end

function T = make_version_pass_table(sweep_gj_dir, sweep_result_name, current_summary)
version_names = ["reliability_sweep_baseline", "reliability_sweep_normalized_v1", ...
    "reliability_sweep_normalized_v2", "reliability_sweep_normalized_v3/fixedT", ...
    "reliability_sweep_normalized_v3/adaptiveT", string(sweep_result_name)];
version_labels = ["baseline", "normalized_v1", "normalized_v2", ...
    "normalized_v3_fixedT", "normalized_v3_adaptiveT", "current"];
tables = cell(1, numel(version_names));
for i = 1:numel(version_names)
    if version_names(i) == string(sweep_result_name)
        tables{i} = current_summary;
    else
        p = fullfile(sweep_gj_dir, 'results', char(version_names(i)), 'reliability_sweep_summary.csv');
        if exist(p, 'file')
            tables{i} = readtable(p);
        else
            tables{i} = table();
        end
    end
end
if isempty(tables{1}) || isempty(tables{end})
    T = table();
    return;
end
T = table();
T.case_id = string(tables{end}.case_id);
T.var_name = string(tables{end}.var_name);
T.var_value = tables{end}.var_value;
for i = 1:numel(tables)
    label = version_labels(i);
    if isempty(tables{i})
        T.(label + "_success") = false(height(T), 1);
        T.(label + "_failure_reason") = strings(height(T), 1);
    else
        [~, ia, ib] = intersect(T.case_id, string(tables{i}.case_id), 'stable');
        success_col = false(height(T), 1);
        reason_col = strings(height(T), 1);
        success_col(ia) = logical(tables{i}.success(ib));
        reason_col(ia) = string(tables{i}.failure_reason(ib));
        T.(label + "_success") = success_col;
        T.(label + "_failure_reason") = reason_col;
    end
end
end

function write_signed_failure_table(summary_path, out_path)
if ~exist(summary_path, 'file')
    return;
end
S = readtable(summary_path);
T = table();
T.case_id = string(S.case_id);
T.var_name = string(S.var_name);
T.var_value = S.var_value;
T.success = logical(S.success);
T.final_x_err = S.final_x_err;
T.final_x_sign = sign_label(S.final_x_err);
T.final_h_err = S.final_h_err;
T.final_h_sign = sign_label(S.final_h_err);
T.final_Va_err = S.final_Va_err;
T.final_Va_sign = sign_label(S.final_Va_err);
T.failure_reason = string(S.failure_reason);
writetable(T, out_path);
end

function labels = sign_label(values)
labels = strings(size(values));
tol = 1e-9;
labels(values > tol) = "over";
labels(values < -tol) = "under";
labels(abs(values) <= tol) = "zero";
end

function plot_group_tracking(group, case_sims, case_targets, fig_dir)
fig = figure('Color', 'w', 'Position', [60, 60, 1400, 860]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
colors = lines(numel(group.values));
legend_text = strings(1, numel(group.values));

for i = 1:numel(group.values)
    case_id = strrep(sprintf('%s_%g', group.name, group.values(i)), '-', 'm');
    sim = case_sims.(case_id);
    target = case_targets.(case_id);
    c = colors(i, :);
    legend_text(i) = sprintf('%s=%g', group.name, group.values(i));

    nexttile(1);
    plot(sim.X(1, :), sim.h_m, 'Color', c, 'LineWidth', 1.4); hold on; grid on;
    plot(target.xf, target.hf, 'o', 'Color', c, 'MarkerFaceColor', c, 'HandleVisibility', 'off');
    xlabel('x / m'); ylabel('h / m'); title('path h-x');

    nexttile(2);
    plot(sim.t, sim.h_m, 'Color', c, 'LineWidth', 1.4); hold on; grid on;
    yline(target.hf, '--', 'Color', c, 'HandleVisibility', 'off');
    xlabel('t / s'); ylabel('h / m'); title('altitude h-t');

    nexttile(3);
    plot(sim.t, sim.X(1, :), 'Color', c, 'LineWidth', 1.4); hold on; grid on;
    yline(target.xf, '--', 'Color', c, 'HandleVisibility', 'off');
    xlabel('t / s'); ylabel('x / m'); title('forward x-t');

    nexttile(4);
    plot(sim.t, sim.Va_mps, 'Color', c, 'LineWidth', 1.4); hold on; grid on;
    yline(target.Vf, '--', 'Color', c, 'HandleVisibility', 'off');
    xlabel('t / s'); ylabel('V_a / m/s'); title('airspeed Va-t');

    nexttile(5);
    plot(sim.t, sim.theta_ref_deg, '--', 'Color', c, 'LineWidth', 1.1); hold on;
    plot(sim.t, sim.theta_deg, '-', 'Color', c, 'LineWidth', 1.4); grid on;
    xlabel('t / s'); ylabel('\theta / deg'); title('theta command/actual');

    nexttile(6);
    stairs(sim.t, sim.mode_id, 'Color', c, 'LineWidth', 1.2); hold on; grid on;
    xlabel('t / s'); ylabel('mode id'); title('mode-t');
    yticks(1:5); yticklabels({'normal', 'safety', 'task', 'capture', 'terminal'});
end

for k = 1:6
    nexttile(k);
    legend(legend_text, 'Location', 'best');
end
sgtitle(sprintf('Reliability sweep tracking overlay: %s', group.name));
exportgraphics(fig, fullfile(fig_dir, sprintf('%s_tracking_overlay.png', group.name)), 'Resolution', 180);
close(fig);
end

function plot_group_metric_summary(group, summary_table, fig_dir)
idx = summary_table.var_name == string(group.name);
T = sortrows(summary_table(idx, :), 'var_value');
x = T.var_value;

fig = figure('Color', 'w', 'Position', [80, 80, 1320, 820]);
tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x, T.final_x_err, 'o-', x, T.final_h_err, 's-', x, T.final_Va_err, '^-', 'LineWidth', 1.4); grid on;
yline(0.5, 'k--'); yline(-0.5, 'k--');
xlabel(group.name); ylabel('error'); title('terminal errors');
legend('x err / m', 'h err / m', 'Va err / m/s', 'Location', 'best');

nexttile;
plot(x, T.min_Va, 'o-', 'LineWidth', 1.4); grid on;
yline(8.0, 'r--');
xlabel(group.name); ylabel('m/s'); title('min Va');

nexttile;
plot(x, T.sat_duration, 'o-', 'LineWidth', 1.4); grid on;
xlabel(group.name); ylabel('s'); title('saturation duration');

nexttile;
plot(x, T.normal_count, 'o-', x, T.task_recovery_count, 's-', ...
    x, T.safety_recovery_count, '^-', 'LineWidth', 1.4); grid on;
xlabel(group.name); ylabel('count'); title('normal/task/safety counts');
legend('normal', 'task recovery', 'safety recovery', 'Location', 'best');

nexttile;
plot(x, T.terminal_refine_count, 'o-', x, T.capture_count, 's-', ...
    x, T.reject_count, '^-', 'LineWidth', 1.4); grid on;
xlabel(group.name); ylabel('count'); title('terminal/capture/reject counts');
legend('terminal refine', 'capture', 'reject', 'Location', 'best');

nexttile;
bar(x, double(T.success)); grid on;
ylim([0, 1.1]);
xlabel(group.name); ylabel('pass'); title('pass/fail');

sgtitle(sprintf('Reliability sweep metric summary: %s', group.name));
exportgraphics(fig, fullfile(fig_dir, sprintf('%s_metric_summary.png', group.name)), 'Resolution', 180);
close(fig);
end
