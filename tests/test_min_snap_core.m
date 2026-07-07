%% test_min_snap_core.m
% Smoke test for the GJ fixed-time minimum-snap solver.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');

out_dir = fullfile(gj_dir, 'results', 'planner_core');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

waypoints = [ ...
    0, 0, -2; ...
    8, 0, -2; ...
    16, 0, -8];
t_breaks = [0, 3, 7];
opts = struct();
opts.v_start = [0, 0, 0];
opts.a_start = [0, 0, 0];
opts.j_start = [0, 0, 0];
opts.v_end = [0, 0, 0];
opts.a_end = [0, 0, 0];
opts.j_end = [0, 0, 0];

traj = gj_solve_min_snap(waypoints, t_breaks, opts);
t = linspace(t_breaks(1), t_breaks(end), 400);
sample = gj_eval_traj(traj, t);

assert(max(traj.constraint_residual_inf) < 1e-6, 'Constraint residual too large.');
assert(norm(sample.p(:, 1)' - waypoints(1, :)) < 1e-8, 'Start point mismatch.');
assert(norm(sample.p(:, end)' - waypoints(end, :)) < 1e-8, 'End point mismatch.');
assert(all(isfinite(sample.p(:))), 'Trajectory sample contains non-finite values.');

save(fullfile(out_dir, 'min_snap_core_log.mat'), 'traj', 'sample', 'waypoints', 't_breaks');

figure('Color', 'w', 'Position', [90 70 1250 850]);
subplot(3, 1, 1);
plot(sample.p(1, :), -sample.p(3, :), 'LineWidth', 1.4); hold on;
plot(waypoints(:, 1), -waypoints(:, 3), 'o', 'MarkerFaceColor', 'auto');
grid on; axis equal;
xlabel('X_N [m]'); ylabel('Altitude [m]');
title('GJ minimum-snap core smoke');

subplot(3, 1, 2);
plot(t, sample.v', 'LineWidth', 1.2);
grid on; ylabel('Velocity [m/s]');
legend('v_x', 'v_y', 'v_z', 'Location', 'best');

subplot(3, 1, 3);
plot(t, sample.a', 'LineWidth', 1.2);
grid on; xlabel('Time [s]'); ylabel('Acceleration [m/s^2]');
legend('a_x', 'a_y', 'a_z', 'Location', 'best');

out_png = fullfile(out_dir, 'min_snap_core_summary.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);
fprintf('Constraint residual inf per dim: [%.3e %.3e %.3e]\n', traj.constraint_residual_inf);
fprintf('===== GJ minimum-snap core smoke passed =====\n');
