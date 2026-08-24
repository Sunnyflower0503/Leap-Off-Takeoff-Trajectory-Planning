function output_dir = tp_export_plan(plan, output_dir)
%TP_EXPORT_PLAN Export one plan to CSV, MAT, and PNG without overwriting.

if nargin < 2 || strlength(string(output_dir)) == 0
    error('TP:Export:MissingDirectory', ...
        'Provide a new output directory path. Existing directories are not overwritten.');
end
output_dir = char(output_dir);
if exist(output_dir, 'dir')
    error('TP:Export:OutputExists', 'Output directory already exists: %s', output_dir);
end
[ok, message] = mkdir(output_dir);
if ~ok, error('TP:Export:CreateFailed', '%s', message); end

sample = plan.sample;
trajectory = trajectory_table(sample);
writetable(trajectory, fullfile(output_dir, 'trajectory.csv'));
writetable(struct2table(plan.metrics, 'AsArray', true), ...
    fullfile(output_dir, 'metrics.csv'));
if isfield(plan, 'constraints')
    writetable(plan.constraints, fullfile(output_dir, 'constraint_audit.csv'));
end
save(fullfile(output_dir, 'plan.mat'), 'plan');

figure_path = fullfile(output_dir, 'trajectory.png');
tp_plot_plan(plan, figure_path);
end

function result = trajectory_table(sample)
result = table(sample.t(:), sample.p(1, :)', sample.p(2, :)', ...
    -sample.p(3, :)', sample.v(1, :)', sample.v(2, :)', ...
    -sample.v(3, :)', sample.a(1, :)', sample.a(2, :)', ...
    -sample.a(3, :)', sample.j(1, :)', sample.j(2, :)', ...
    -sample.j(3, :)', vecnorm(sample.snap, 2, 1)', ...
    'VariableNames', {'time_s', 'x_m', 'y_m', 'height_m', ...
    'vx_mps', 'vy_mps', 'height_rate_mps', ...
    'ax_mps2', 'ay_mps2', 'height_accel_mps2', ...
    'jx_mps3', 'jy_mps3', 'height_jerk_mps3', 'snap_norm_mps4'});
end
