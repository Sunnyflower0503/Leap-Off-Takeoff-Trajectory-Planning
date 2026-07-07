%% plot_kkt_qp_fit_metrics.m
% Summarize how closely the raw realtime fast-KKT preview follows the
% constrained-QP reference over the task horizon.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
result_dir = fullfile(gj_dir, 'results', 'initial_support_angle_envelope_relaxed_v4');
fig_dir = fullfile(result_dir, 'figures');
summary_file = fullfile(result_dir, 'initial_support_angle_envelope_summary.csv');

if ~exist(fig_dir, 'dir')
    mkdir(fig_dir);
end
if ~exist(summary_file, 'file')
    error('Missing summary file: %s. Run run_initial_support_angle_envelope.m first.', summary_file);
end

summary = readtable(summary_file);
required = ["theta_initial_deg", "realtime_kkt_agreement_pass", ...
    "realtime_kkt_rmse_x_m", "realtime_kkt_rmse_h_m", ...
    "realtime_kkt_rmse_path_m", "realtime_kkt_max_abs_path_m", ...
    "realtime_kkt_endpoint_x_error_m", "realtime_kkt_endpoint_h_error_m", ...
    "realtime_kkt_norm_rmse_path_pct", "realtime_kkt_fit_score"];
missing = required(~ismember(required, string(summary.Properties.VariableNames)));
if ~isempty(missing)
    error('Summary file is missing KKT-QP fit fields: %s', strjoin(missing, ', '));
end

fit = summary(:, required);
writetable(fit, fullfile(result_dir, 'kkt_qp_fit_metrics.csv'));

theta = fit.theta_initial_deg;
fig = figure('Color', 'w', 'Position', [100, 100, 1120, 760]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(theta, fit.realtime_kkt_rmse_x_m, 'o-', ...
    theta, fit.realtime_kkt_rmse_h_m, 's-', ...
    theta, fit.realtime_kkt_rmse_path_m, '^-', 'LineWidth', 1.5);
grid on; xlabel('initial support pitch angle / deg'); ylabel('RMSE');
legend('x RMSE / m', 'h RMSE / m', 'path RMSE / m', 'Location', 'best');
title('raw realtime fast-KKT preview vs constrained QP');

nexttile;
plot(theta, fit.realtime_kkt_fit_score, 'o-', 'LineWidth', 1.5);
grid on; xlabel('initial support pitch angle / deg'); ylabel('fit score / 100');
ylim([0, 100]);
title('KKT-QP fit score');

nexttile;
plot(theta, fit.realtime_kkt_max_abs_path_m, 'o-', 'LineWidth', 1.5);
grid on; xlabel('initial support pitch angle / deg'); ylabel('max path error / m');
title('worst preview path deviation');

nexttile;
plot(theta, fit.realtime_kkt_endpoint_x_error_m, 'o-', ...
    theta, fit.realtime_kkt_endpoint_h_error_m, 's-', 'LineWidth', 1.5);
grid on; xlabel('initial support pitch angle / deg'); ylabel('terminal preview error / m');
legend('x endpoint error', 'h endpoint error', 'Location', 'best');
title('terminal preview mismatch');

sgtitle('KKT-QP fit metrics: raw realtime fast-KKT preview vs constrained QP');
saveas(fig, fullfile(fig_dir, 'kkt_qp_fit_metrics.png'));
savefig(fig, fullfile(fig_dir, 'kkt_qp_fit_metrics.fig'));

disp(fit);
fprintf('Saved: %s\n', fullfile(result_dir, 'kkt_qp_fit_metrics.csv'));
fprintf('Saved: %s\n', fullfile(fig_dir, 'kkt_qp_fit_metrics.png'));
