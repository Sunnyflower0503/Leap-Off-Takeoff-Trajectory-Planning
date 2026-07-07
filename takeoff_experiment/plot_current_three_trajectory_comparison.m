%% plot_current_three_trajectory_comparison.m
% Plot the current three curves using two interpretations:
% 1) constrained QP vs raw realtime KKT preview vs actual closed loop.
% 2) constrained QP vs command reference sent to controller vs actual closed loop.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);

compare_log = fullfile(gj_dir, 'results', 'compare_endpoint_fast', ...
    'compare_endpoint_fast_log.mat');
realtime_log = fullfile(gj_dir, 'results', 'takeoff_realtime_replan_shaped_20hz', ...
    'realtime_replan_shaped_log.mat');

out_dir = fullfile(gj_dir, 'results', 'trajectory_error_analysis', 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

cmp = load(compare_log);
rt = load(realtime_log);

t_qp = cmp.t(:);
x_qp = cmp.sample_constrained.p(1, :).';
h_qp = -cmp.sample_constrained.p(3, :).';
Va_qp = cmp.ref_constrained.Va_ref_mps(:);

t_actual = rt.sim.t(:);
x_actual = rt.sim.X(1, :).';
h_actual = rt.sim.h_m(:);
Va_actual = rt.sim.Va_mps(:);

if isfield(rt.sim, 'cmd_x_ref_m')
    t_kkt = rt.sim.t(:);
    x_kkt = rt.sim.cmd_x_ref_m(:);
    h_kkt = rt.sim.cmd_h_ref_m(:);
    Va_kkt = rt.sim.Va_ref_mps(:);
    kkt_label = 'realtime KKT command ref';
elseif isfield(rt.sim, 'kkt_preview_x_ref_m')
    t_kkt = rt.sim.t(:);
    x_kkt = rt.sim.kkt_preview_x_ref_m(:);
    h_kkt = rt.sim.kkt_preview_h_ref_m(:);
    Va_kkt = rt.sim.kkt_preview_Va_ref_mps(:);
    kkt_label = 'realtime KKT preview ref';
else
    t_kkt = cmp.t(:);
    x_kkt = cmp.sample_fast_shaped.p(1, :).';
    h_kkt = -cmp.sample_fast_shaped.p(3, :).';
    Va_kkt = cmp.ref_fast_shaped.Va_ref_mps(:);
    kkt_label = 'initial endpoint-fast-shaped KKT';
end

fig = figure('Color', 'w', 'Position', [80 80 1200 760]);
tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x_qp, h_qp, 'LineWidth', 2.2); hold on;
plot(x_kkt, h_kkt, '--', 'LineWidth', 2.2);
plot(x_actual, h_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('x (m)');
ylabel('h (m)');
title('Path: h vs x');
legend({'constrained QP', kkt_label, 'actual closed loop'}, ...
    'Location', 'southeast');

nexttile;
plot(t_qp, h_qp, 'LineWidth', 2.2); hold on;
plot(t_kkt, h_kkt, '--', 'LineWidth', 2.2);
plot(t_actual, h_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('h (m)');
title('Height vs time');

nexttile;
plot(t_qp, x_qp, 'LineWidth', 2.2); hold on;
plot(t_kkt, x_kkt, '--', 'LineWidth', 2.2);
plot(t_actual, x_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('x (m)');
title('Forward distance vs time');

nexttile;
plot(t_qp, Va_qp, 'LineWidth', 2.2); hold on;
plot(t_kkt, Va_kkt, '--', 'LineWidth', 2.2);
plot(t_actual, Va_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('Va (m/s)');
title('Airspeed vs time');

sgtitle('Current three-trajectory comparison');

png_path = fullfile(out_dir, 'current_three_trajectory_comparison.png');
fig_path = fullfile(out_dir, 'current_three_trajectory_comparison.fig');
exportgraphics(fig, png_path, 'Resolution', 180);
savefig(fig, fig_path);

if isfield(rt.sim, 'kkt_preview_x_ref_m') && isfield(rt.sim, 'cmd_x_ref_m')
    plot_three_curve_report(out_dir, ...
        'qp_vs_raw_realtime_kkt_preview_vs_actual', ...
        'QP vs raw realtime KKT preview vs actual', ...
        t_qp, x_qp, h_qp, Va_qp, ...
        rt.sim.t(:), rt.sim.kkt_preview_x_ref_m(:), rt.sim.kkt_preview_h_ref_m(:), ...
        rt.sim.kkt_preview_Va_ref_mps(:), 'raw realtime KKT preview', ...
        t_actual, x_actual, h_actual, Va_actual);

    plot_three_curve_report(out_dir, ...
        'qp_vs_command_ref_vs_actual', ...
        'QP vs command ref vs actual', ...
        t_qp, x_qp, h_qp, Va_qp, ...
        rt.sim.t(:), rt.sim.cmd_x_ref_m(:), rt.sim.cmd_h_ref_m(:), ...
        rt.sim.Va_ref_mps(:), 'command ref sent to controller', ...
        t_actual, x_actual, h_actual, Va_actual);
end

fprintf('Saved: %s\n', png_path);
fprintf('Saved: %s\n', fig_path);

function plot_three_curve_report(out_dir, stem, title_text, ...
    t_qp, x_qp, h_qp, Va_qp, ...
    t_ref, x_ref, h_ref, Va_ref, ref_label, ...
    t_actual, x_actual, h_actual, Va_actual)
fig = figure('Color', 'w', 'Position', [90 90 1220 780]);
tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(x_qp, h_qp, 'LineWidth', 2.2); hold on;
plot(x_ref, h_ref, '--', 'LineWidth', 2.2);
plot(x_actual, h_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('x (m)');
ylabel('h (m)');
title('Path: h vs x');
legend({'constrained QP', ref_label, 'actual closed loop'}, 'Location', 'southeast');

nexttile;
plot(t_qp, h_qp, 'LineWidth', 2.2); hold on;
plot(t_ref, h_ref, '--', 'LineWidth', 2.2);
plot(t_actual, h_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('h (m)');
title('Height vs time');

nexttile;
plot(t_qp, x_qp, 'LineWidth', 2.2); hold on;
plot(t_ref, x_ref, '--', 'LineWidth', 2.2);
plot(t_actual, x_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('x (m)');
title('Forward distance vs time');

nexttile;
plot(t_qp, Va_qp, 'LineWidth', 2.2); hold on;
plot(t_ref, Va_ref, '--', 'LineWidth', 2.2);
plot(t_actual, Va_actual, ':', 'LineWidth', 2.4);
grid on; box on;
xlabel('time (s)');
ylabel('Va (m/s)');
title('Airspeed vs time');

sgtitle(title_text);
exportgraphics(fig, fullfile(out_dir, stem + ".png"), 'Resolution', 180);
savefig(fig, fullfile(out_dir, stem + ".fig"));
fprintf('Saved: %s\n', fullfile(out_dir, stem + ".png"));
end
