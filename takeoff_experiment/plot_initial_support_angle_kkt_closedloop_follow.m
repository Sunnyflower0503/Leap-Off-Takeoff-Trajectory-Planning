%% plot_initial_support_angle_kkt_closedloop_follow.m
% Compare constrained QP, raw realtime KKT preview, command reference, and
% actual closed-loop trajectories for initial support angles 30-60 deg.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');
addpath(fullfile(gj_dir, 'fw_controller'), '-begin');
fw_setup_paths();

result_dir = fullfile(gj_dir, 'results', 'initial_support_angle_envelope_relaxed_v4');
log_file = fullfile(result_dir, 'initial_support_angle_envelope_log.mat');
fig_dir = fullfile(result_dir, 'figures');
if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end
if ~exist(log_file, 'file')
    error('Missing envelope log: %s. Run run_initial_support_angle_envelope.m first.', log_file);
end

data = load(log_file, 'summary', 'artifacts');
summary = data.summary;
artifacts = data.artifacts;
theta_set = summary.theta_initial_deg(isfinite(summary.theta_initial_deg)).';

rows = repmat(empty_row(), numel(theta_set), 1);
colors = lines(4);

f_path = figure('Color', 'w', 'Position', [60, 60, 1320, 860]);
tiledlayout(3, 3, 'Padding', 'compact', 'TileSpacing', 'compact');

f_time = figure('Color', 'w', 'Position', [100, 100, 1320, 860]);
tiledlayout(3, 3, 'Padding', 'compact', 'TileSpacing', 'compact');

for i = 1:numel(theta_set)
    theta0 = theta_set(i);
    idx = find(abs(summary.theta_initial_deg - theta0) < 1e-9, 1);
    if isempty(idx)
        continue;
    end
    artifact = artifacts{idx};
    sample_qp = artifact.sample_qp;
    ref_qp = artifact.ref_qp;
    log_path = fullfile(result_dir, 'closedloop_cases', ...
        sprintf('theta_%02.0fdeg', theta0), 'realtime_replan_shaped_log.mat');
    if ~exist(log_path, 'file')
        warning('Missing closed-loop log for theta0 %.1f deg: %s', theta0, log_path);
        continue;
    end
    saved = load(log_path, 'sim', 'metrics');
    sim = saved.sim;
    metrics = saved.metrics;
    terminal_idx = min(sim.terminal_idx, numel(sim.t));
    terminal_range = 1:terminal_idx;

    rows(i) = summarize_case(theta0, sample_qp, ref_qp, sim, metrics);

    figure(f_path);
    nexttile;
    plot(sample_qp.p(1, :), -sample_qp.p(3, :), '-', 'Color', colors(1, :), 'LineWidth', 1.5); hold on;
    plot(sim.kkt_preview_x_ref_m(terminal_range), sim.kkt_preview_h_ref_m(terminal_range), '--', 'Color', colors(2, :), 'LineWidth', 1.3);
    plot(sim.cmd_x_ref_m(terminal_range), sim.cmd_h_ref_m(terminal_range), ':', 'Color', colors(3, :), 'LineWidth', 1.5);
    plot(sim.X(1, terminal_range), sim.h_m(terminal_range), '-', 'Color', colors(4, :), 'LineWidth', 1.3);
    plot(sim.x_target_m, sim.h_target_m, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 4);
    grid on; xlabel('x / m'); ylabel('h / m');
    title(sprintf('\\theta_0 = %.0f deg', theta0));
    if i == 1
        legend('constrained QP', 'raw realtime KKT preview', ...
            'command ref', 'actual closed loop', 'target', 'Location', 'best');
    end

    figure(f_time);
    nexttile;
    plot(sample_qp.t, -sample_qp.p(3, :), '-', 'Color', colors(1, :), 'LineWidth', 1.5); hold on;
    plot(sim.t(terminal_range), sim.kkt_preview_h_ref_m(terminal_range), '--', 'Color', colors(2, :), 'LineWidth', 1.3);
    plot(sim.t(terminal_range), sim.cmd_h_ref_m(terminal_range), ':', 'Color', colors(3, :), 'LineWidth', 1.5);
    plot(sim.t(terminal_range), sim.h_m(terminal_range), '-', 'Color', colors(4, :), 'LineWidth', 1.3);
    xline(sim.t(terminal_idx), 'k:', 'T');
    grid on; xlabel('time / s'); ylabel('h / m');
    title(sprintf('\\theta_0 = %.0f deg', theta0));
    if i == 1
        legend('constrained QP', 'raw realtime KKT preview', ...
            'command ref', 'actual closed loop', 'T', 'Location', 'best');
    end
end

figure(f_path);
sgtitle('Initial support angle sweep: QP vs raw realtime KKT preview vs command vs actual, plotted to QP terminal time');
saveas(f_path, fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_paths.png'));
savefig(f_path, fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_paths.fig'));

figure(f_time);
sgtitle('Initial support angle sweep: height tracking over QP task horizon');
saveas(f_time, fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_height_time.png'));
savefig(f_time, fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_height_time.fig'));

follow_summary = struct2table(rows);
writetable(follow_summary, fullfile(result_dir, 'initial_support_angle_kkt_closedloop_follow_summary.csv'));

disp(follow_summary(:, {'theta_initial_deg', 'kkt_preview_pass', ...
    'tracking_success', 'kkt_rmse_h_m', 'actual_rmse_h_m', ...
    'final_x_error_m', 'final_altitude_error_m', 'final_Va_mps'}));
fprintf('Saved: %s\n', fullfile(result_dir, 'initial_support_angle_kkt_closedloop_follow_summary.csv'));
fprintf('Saved: %s\n', fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_paths.png'));
fprintf('Saved: %s\n', fullfile(fig_dir, 'initial_support_angle_kkt_closedloop_height_time.png'));

function row = empty_row()
row = struct();
row.theta_initial_deg = NaN;
row.kkt_preview_pass = false;
row.tracking_success = false;
row.kkt_rmse_x_m = NaN;
row.kkt_rmse_h_m = NaN;
row.kkt_max_abs_h_m = NaN;
row.cmd_rmse_h_m = NaN;
row.actual_rmse_h_m = NaN;
row.actual_max_abs_h_m = NaN;
row.final_x_error_m = NaN;
row.final_altitude_error_m = NaN;
row.final_Va_mps = NaN;
row.max_throttle = NaN;
row.max_pitch_moment_fraction = NaN;
row.validator_fail_count = NaN;
row.accept_count = NaN;
row.reject_count = NaN;
end

function row = summarize_case(theta0, sample_qp, ref_qp, sim, metrics)
row = empty_row();
row.theta_initial_deg = theta0;
t_qp = sample_qp.t;
t = sim.t(:).';
valid = isfinite(t) & t <= max(t_qp) + 1e-9;

qp_x = interp1(t_qp, sample_qp.p(1, :), t(valid), 'linear', 'extrap');
qp_h = interp1(t_qp, -sample_qp.p(3, :), t(valid), 'linear', 'extrap');

kkt_x = sim.kkt_preview_x_ref_m(valid);
kkt_h = sim.kkt_preview_h_ref_m(valid);
cmd_h = sim.cmd_h_ref_m(valid);
actual_h = sim.h_m(valid);

kkt_valid = isfinite(kkt_x) & isfinite(kkt_h);
cmd_valid = isfinite(cmd_h);
actual_valid = isfinite(actual_h);

dx_kkt = kkt_x(kkt_valid) - qp_x(kkt_valid);
dh_kkt = kkt_h(kkt_valid) - qp_h(kkt_valid);
row.kkt_rmse_x_m = sqrt(mean(dx_kkt.^2));
row.kkt_rmse_h_m = sqrt(mean(dh_kkt.^2));
row.kkt_max_abs_h_m = max(abs(dh_kkt));
row.kkt_preview_pass = row.kkt_rmse_x_m <= 1.0 ...
    && row.kkt_rmse_h_m <= 1.0 ...
    && row.kkt_max_abs_h_m <= 1.8;

dh_cmd = cmd_h(cmd_valid) - qp_h(cmd_valid);
row.cmd_rmse_h_m = sqrt(mean(dh_cmd.^2));

dh_actual = actual_h(actual_valid) - qp_h(actual_valid);
row.actual_rmse_h_m = sqrt(mean(dh_actual.^2));
row.actual_max_abs_h_m = max(abs(dh_actual));

row.tracking_success = logical(get_metric_scalar(metrics, 'tracking_success'));
row.final_x_error_m = get_metric_scalar(metrics, 'final_x_error_m');
row.final_altitude_error_m = get_metric_scalar(metrics, 'final_altitude_error_m');
row.final_Va_mps = get_metric_scalar(metrics, 'final_Va_mps');
row.max_throttle = get_metric_scalar(metrics, 'max_throttle');
row.max_pitch_moment_fraction = get_metric_scalar(metrics, 'max_pitch_moment_fraction');
row.validator_fail_count = get_metric_scalar(metrics, 'validator_fail_count');
row.accept_count = get_metric_scalar(metrics, 'accept_count');
row.reject_count = get_metric_scalar(metrics, 'reject_count');
end

function v = get_metric_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end
