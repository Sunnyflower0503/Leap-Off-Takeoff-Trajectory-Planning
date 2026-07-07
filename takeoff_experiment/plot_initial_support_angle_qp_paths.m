%% plot_initial_support_angle_qp_paths.m
% Plot constrained-QP planned paths for each initial support pitch angle.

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

colors = lines(numel(artifacts));

f1 = figure('Color', 'w', 'Position', [80, 80, 1120, 760]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample), continue; end
    plot(sample.p(1, :), -sample.p(3, :), 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('x / m'); ylabel('h / m'); title('QP planned path: h vs x');
legend('Location', 'bestoutside');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i}); %#ok<ASGLU>
    if isempty(sample), continue; end
    plot(sample.t, -sample.p(3, :), 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('time / s'); ylabel('h / m'); title('QP height vs time');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.Va_ref_mps, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('time / s'); ylabel('Va ref / m/s'); title('QP path speed');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.theta_ref_deg, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('time / s'); ylabel('\theta ref / deg'); title('QP pitch-reference semantic');

sgtitle('Constrained-QP paths under initial support pitch angle sweep');
saveas(f1, fullfile(fig_dir, 'initial_support_angle_qp_paths.png'));
savefig(f1, fullfile(fig_dir, 'initial_support_angle_qp_paths.fig'));

f2 = figure('Color', 'w', 'Position', [120, 120, 1120, 760]);
tiledlayout(2, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.gamma_deg, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('time / s'); ylabel('\gamma / deg'); title('path angle');
legend('Location', 'bestoutside');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.alpha_ref_deg, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
grid on; xlabel('time / s'); ylabel('\alpha ref / deg'); title('alpha semantic');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.throttle_est, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
yline(0.95, 'k--', 'max throttle');
grid on; xlabel('time / s'); ylabel('throttle est'); title('throttle semantic');

nexttile;
hold on;
for i = 1:numel(artifacts)
    [sample, ref, theta0] = get_qp_artifact(artifacts{i});
    if isempty(sample) || isempty(ref), continue; end
    plot(sample.t, ref.pitch_moment_fraction, 'LineWidth', 1.5, ...
        'Color', colors(i, :), 'DisplayName', sprintf('\\theta_0 %.0f deg', theta0));
end
yline(0.8, 'k--', 'validator limit');
grid on; xlabel('time / s'); ylabel('pitch moment fraction'); title('pitch-moment semantic');

sgtitle('Constrained-QP semantic curves under initial support pitch angle sweep');
saveas(f2, fullfile(fig_dir, 'initial_support_angle_qp_semantics.png'));
savefig(f2, fullfile(fig_dir, 'initial_support_angle_qp_semantics.fig'));

fprintf('Saved: %s\n', fullfile(fig_dir, 'initial_support_angle_qp_paths.png'));
fprintf('Saved: %s\n', fullfile(fig_dir, 'initial_support_angle_qp_semantics.png'));
disp(summary(:, {'theta_initial_deg', 'qp_exitflag', 'qp_max_slack', ...
    'qp_max_gamma_deg', 'qp_max_throttle', 'qp_max_pitch_moment', ...
    'qp_min_late_Va_mps'}));

function [sample, ref, theta0] = get_qp_artifact(artifact)
sample = [];
ref = [];
theta0 = NaN;
if ~isstruct(artifact)
    return;
end
if isfield(artifact, 'c') && isfield(artifact.c, 'theta_initial_deg')
    theta0 = artifact.c.theta_initial_deg;
end
if isfield(artifact, 'sample_qp')
    sample = artifact.sample_qp;
end
if isfield(artifact, 'ref_qp')
    ref = artifact.ref_qp;
end
end
