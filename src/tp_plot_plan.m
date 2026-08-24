function fig = tp_plot_plan(plan, output_file)
%TP_PLOT_PLAN Plot path and derivative histories for one trajectory.

if nargin < 2, output_file = ''; end
sample = plan.sample;
request = plan.request;
if isfield(plan, 'constraint_spec')
    spec = plan.constraint_spec;
elseif isfield(plan, 'config')
    spec = plan.config.constraints;
    spec.h_start_m = -request.initial.p_ned_m(3);
    spec.h_f_m = -request.target.p_ned_m(3);
    spec.phase_height_origin_m = spec.h_start_m;
    spec.phase_height_total_delta_m = spec.h_f_m - spec.h_start_m;
else
    error('TP:Plot:MissingConfig', 'Plan has no constraint specification.');
end
tau = sample.t / request.duration_s;
[height_ref, height_lower, height_upper] = gj_takeoff_height_schedule( ...
    tau, -request.initial.p_ned_m(3), -request.target.p_ned_m(3), ...
    spec, request.duration_s);

visible = 'on';
if strlength(string(output_file)) > 0, visible = 'off'; end
fig = figure('Color', 'w', 'Visible', visible, 'Position', [80, 80, 1280, 720]);
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile;
plot(sample.p(1, :), -sample.p(3, :), 'b-', 'LineWidth', 1.7); hold on;
plot(sample.p(1, :), height_ref, 'g-.', ...
    sample.p(1, :), height_lower, 'k--', ...
    sample.p(1, :), height_upper, 'r--', 'LineWidth', 1.1);
grid on; xlabel('x / m'); ylabel('height / m'); title('path');
legend('planned', 'three-stage reference', 'lower corridor', ...
    'upper corridor', 'Location', 'best');
nexttile;
plot(sample.t, sample.v(1, :), 'b-', ...
    sample.t, -sample.v(3, :), 'm-', 'LineWidth', 1.4);
grid on; xlabel('time / s'); ylabel('velocity / m s^{-1}');
legend('V_x', 'height rate', 'Location', 'best'); title('velocity');
nexttile;
plot(sample.t, sample.a(1, :), 'b-', ...
    sample.t, -sample.a(3, :), 'm-', 'LineWidth', 1.4);
grid on; xlabel('time / s'); ylabel('acceleration / m s^{-2}');
legend('a_x', 'height acceleration', 'Location', 'best'); title('acceleration');
nexttile;
plot(sample.t, sample.j(1, :), 'b-', ...
    sample.t, -sample.j(3, :), 'm-', 'LineWidth', 1.4);
grid on; xlabel('time / s'); ylabel('jerk / m s^{-3}');
legend('j_x', 'height jerk', 'Location', 'best'); title('jerk');
sgtitle(sprintf('%s — %s', plan.request.name, plan.kind), 'Interpreter', 'none');

if strlength(string(output_file)) > 0
    exportgraphics(fig, output_file, 'Resolution', 180);
    close(fig);
end
end
