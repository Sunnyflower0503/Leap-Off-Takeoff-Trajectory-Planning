%% test_takeoff_high_aoa_openloop.m
% First task-level open-loop check for a high-AoA jump/takeoff trajectory.

clear; clc; close all;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
addpath(fullfile(gj_dir, 'planner'), '-begin');
addpath(fullfile(gj_dir, 'model'), '-begin');

out_dir = fullfile(gj_dir, 'results', 'takeoff_high_aoa', 'openloop');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

alpha_initial_deg = 45;
opts = struct();
opts.height_initial_m = 0.0;
opts.height_final_m = 10.0;
opts.Va_final_mps = 10.0;
opts.alpha_final_deg = 5.0;
opts.theta_initial_deg = 45.0;
opts.t_total = 12.0;
opts.range_m = 65.0;
opts.jump_fraction = 0.54;
opts.jump_distance_m = 35.0;
opts.ground_roll_fraction = 0.0;
problem = gj_takeoff_problem(alpha_initial_deg, opts);
t = linspace(problem.t_breaks(1), problem.t_breaks(end), 500);
ref = gj_make_ref_schedule(problem, t);
s = ref.sample;

speed_path = vecnorm(s.v, 2, 1);
accel_path = vecnorm(s.a, 2, 1);
snap_path = vecnorm(s.snap, 2, 1);
altitude = -s.p(3, :);

idx_eval = speed_path > 0.5;
metrics = struct();
metrics.alpha_initial_deg = problem.alpha_initial_deg;
metrics.alpha_final_deg = problem.alpha_final_deg;
metrics.theta_initial_deg = problem.theta_initial_deg;
metrics.theta_final_deg = problem.theta_final_deg;
metrics.Va_final_target_mps = problem.Va_final_mps;
metrics.final_altitude_m = altitude(end);
metrics.final_speed_path_mps = speed_path(end);
metrics.final_gamma_deg = ref.gamma_ref_deg(end);
metrics.final_alpha_ref_deg = ref.alpha_ref_deg(end);
metrics.min_alpha_ref_deg_eval = min(ref.alpha_ref_deg(idx_eval));
metrics.max_speed_path_mps = max(speed_path);
metrics.max_accel_path_mps2 = max(accel_path);
metrics.max_snap_path = max(snap_path);
metrics.max_gamma_deg_eval = max(ref.gamma_ref_deg(idx_eval));
metrics.min_gamma_deg_eval = min(ref.gamma_ref_deg(idx_eval));
metrics.max_altitude_m = max(altitude);
metrics.min_altitude_m = min(altitude);
metrics.min_dx_m = min(diff(s.p(1, :)));
metrics.min_dh_m = min(diff(altitude));
metrics.monotonic_x = all(diff(s.p(1, :)) >= -1e-3);
metrics.monotonic_altitude = all(diff(altitude) >= -5e-2);
metrics.no_altitude_overshoot = max(altitude) <= opts.height_final_m + 5e-2;
metrics.no_altitude_undershoot = min(altitude) >= opts.height_initial_m - 1e-4;
alpha_schedule = (1 - smoothstep((t - t(1)) / max(t(end) - t(1), eps))) * problem.alpha_initial_deg ...
    + smoothstep((t - t(1)) / max(t(end) - t(1), eps)) * problem.alpha_final_deg;
metrics.rms_alpha_schedule_error_deg = rms(ref.alpha_ref_deg(idx_eval) - alpha_schedule(idx_eval));

fprintf('===== GJ takeoff high-AoA open-loop task check =====\n');
fprintf('Initial alpha/theta: %.1f / %.1f deg\n', ...
    metrics.alpha_initial_deg, metrics.theta_initial_deg);
fprintf('Final alpha/theta: %.1f / %.1f deg\n', ...
    metrics.alpha_final_deg, metrics.theta_final_deg);
fprintf('Final Va target: %.2f m/s\n', metrics.Va_final_target_mps);
fprintf('Final altitude: %.3f m\n', metrics.final_altitude_m);
fprintf('Final path speed: %.3f m/s\n', metrics.final_speed_path_mps);
fprintf('Final gamma: %.3f deg\n', metrics.final_gamma_deg);
fprintf('Final alpha ref: %.3f deg\n', metrics.final_alpha_ref_deg);
fprintf('Minimum alpha ref: %.3f deg\n', metrics.min_alpha_ref_deg_eval);
fprintf('Gamma range: %.3f to %.3f deg\n', ...
    metrics.min_gamma_deg_eval, metrics.max_gamma_deg_eval);
fprintf('Altitude range: %.3f to %.3f m\n', ...
    metrics.min_altitude_m, metrics.max_altitude_m);
fprintf('Max path accel: %.3f m/s^2\n', metrics.max_accel_path_mps2);
fprintf('Minimum dx between samples: %.6f m\n', metrics.min_dx_m);
fprintf('Minimum dh between samples: %.6f m\n', metrics.min_dh_m);

assert(metrics.monotonic_x, 'Takeoff path x is not monotonic.');
assert(metrics.monotonic_altitude, 'Takeoff altitude is not monotonic.');
assert(metrics.no_altitude_overshoot, 'Takeoff altitude overshoots the target height.');
assert(metrics.no_altitude_undershoot, 'Takeoff altitude goes below the initial height.');
assert(metrics.max_gamma_deg_eval < 50, 'Takeoff path angle is too steep for the current jump-takeoff task.');
assert(metrics.min_alpha_ref_deg_eval > 0, 'Reference alpha becomes non-positive during takeoff.');

save(fullfile(out_dir, 'takeoff_high_aoa_openloop_log.mat'), ...
    'problem', 'ref', 'metrics');
writetable(struct2table(metrics), fullfile(out_dir, 'takeoff_high_aoa_openloop_metrics.csv'));

plot_takeoff_openloop(problem, ref, speed_path, accel_path);
out_png = fullfile(out_dir, 'takeoff_high_aoa_openloop_summary.png');
print(gcf, out_png, '-dpng', '-r180');
fprintf('Saved: %s\n', out_png);
fprintf('===== Takeoff high-AoA open-loop task check complete =====\n');

function plot_takeoff_openloop(problem, ref, speed_path, accel_path)
s = ref.sample;
altitude = -s.p(3, :);

figure('Color', 'w', 'Position', [80 60 1300 950]);
subplot(4, 1, 1);
plot(s.p(1, :), altitude, 'LineWidth', 1.4); hold on;
plot(problem.waypoints(:, 1), -problem.waypoints(:, 3), 'o', 'MarkerFaceColor', 'auto');
grid on; axis equal;
xlabel('X_N [m]'); ylabel('Altitude [m]');
title(sprintf('High-AoA takeoff open-loop trajectory, alpha target %.0f deg', ...
    problem.alpha_initial_deg));

subplot(4, 1, 2);
plot(ref.t, ref.theta_ref_deg, 'LineWidth', 1.3); hold on;
plot(ref.t, ref.gamma_ref_deg, 'LineWidth', 1.3);
plot(ref.t, ref.alpha_ref_deg, 'LineWidth', 1.3);
yline(problem.alpha_initial_deg, ':');
yline(problem.alpha_final_deg, '--');
grid on; ylabel('Angle [deg]');
legend('\theta ref', '\gamma path', '\alpha ref', '\alpha initial', '\alpha final', 'Location', 'best');

subplot(4, 1, 3);
plot(ref.t, speed_path, 'LineWidth', 1.3); hold on;
plot(ref.t, ref.Va_ref, '--', 'LineWidth', 1.2);
grid on; ylabel('Speed [m/s]');
legend('path speed', 'Va schedule', 'Location', 'best');

subplot(4, 1, 4);
plot(ref.t, accel_path, 'LineWidth', 1.3);
grid on; xlabel('Time [s]'); ylabel('|a| [m/s^2]');
end

function y = smoothstep(x)
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2 * x);
end
