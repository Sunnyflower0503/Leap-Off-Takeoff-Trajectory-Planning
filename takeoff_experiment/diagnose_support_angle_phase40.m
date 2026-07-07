%% diagnose_support_angle_phase40.m
% Split the theta0 = 40 deg closed-loop result into three physical phases:
% 1) high-AoA jump/climb, 2) attitude transition, 3) terminal climb.

clear; clc;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
result_dir = fullfile(gj_dir, 'results', 'initial_support_angle_envelope_relaxed_v4');
log_file = fullfile(result_dir, 'closedloop_cases', 'theta_40deg', ...
    'realtime_replan_shaped_log.mat');

saved = load(log_file, 'sim', 'metrics');
sim = saved.sim;
metrics = saved.metrics;

t_terminal = sim.t(sim.terminal_idx);
jump_exit_t = get_metric_scalar(metrics, 'jump_exit_time_s');
terminal_refine_t = get_metric_scalar(metrics, 'terminal_refine_start_time_s');
if ~isfinite(jump_exit_t)
    jump_exit_t = 1.6;
end
if ~isfinite(terminal_refine_t)
    terminal_refine_t = 0.65 * t_terminal;
end

phase_defs = [
    struct('name', "phase1_high_aoa_climb", 't0', 0.0, 't1', jump_exit_t)
    struct('name', "phase2_attitude_transition", 't0', jump_exit_t, 't1', terminal_refine_t)
    struct('name', "phase3_terminal_climb", 't0', terminal_refine_t, 't1', t_terminal)
];

rows = repmat(empty_row(), numel(phase_defs), 1);
for i = 1:numel(phase_defs)
    rows(i) = summarize_phase(phase_defs(i), sim);
end

phase_summary = struct2table(rows);
out_file = fullfile(result_dir, 'support_angle_40deg_phase_diagnostics.csv');
writetable(phase_summary, out_file);
disp(phase_summary);
fprintf('Saved: %s\n', out_file);

function row = empty_row()
row = struct();
row.phase = "";
row.t0_s = NaN;
row.t1_s = NaN;
row.duration_s = NaN;
row.h_start_m = NaN;
row.h_end_m = NaN;
row.x_start_m = NaN;
row.x_end_m = NaN;
row.x_cmd_end_m = NaN;
row.x_error_end_m = NaN;
row.h_cmd_end_m = NaN;
row.h_deficit_end_m = NaN;
row.rmse_h_actual_minus_cmd_m = NaN;
row.rmse_theta_error_deg = NaN;
row.mean_gamma_deg = NaN;
row.mean_gamma_ref_deg = NaN;
row.mean_hdot_mps = NaN;
row.mean_hdot_cmd_mps = NaN;
row.max_abs_pitch_delta = NaN;
row.pitch_delta_sat_fraction = NaN;
row.pitch_priority_fraction = NaN;
row.max_elevon_deg = NaN;
row.elevon_sat_fraction = NaN;
row.max_pitch_moment_fraction = NaN;
row.pitch_moment_sat_fraction = NaN;
row.max_throttle = NaN;
row.throttle_sat_fraction = NaN;
row.min_Va_mps = NaN;
row.mean_Va_mps = NaN;
end

function row = summarize_phase(def, sim)
row = empty_row();
row.phase = def.name;
row.t0_s = def.t0;
row.t1_s = def.t1;
row.duration_s = max(def.t1 - def.t0, 0);

t = sim.t(:).';
idx = t >= def.t0 - 1e-9 & t <= def.t1 + 1e-9 & t <= sim.t(sim.terminal_idx) + 1e-9;
if ~any(idx)
    return;
end

phase_t = t(idx);
h = sim.h_m(idx);
h_cmd = sim.cmd_h_ref_m(idx);
x = sim.X(1, idx);
x_cmd = sim.cmd_x_ref_m(idx);
dt = median(diff(t), 'omitnan');
if ~isfinite(dt) || dt <= 0
    dt = 0.01;
end
hdot = gradient(sim.h_m, dt);
hdot_cmd = gradient(sim.cmd_h_ref_m, dt);

row.h_start_m = h(1);
row.h_end_m = h(end);
row.x_start_m = x(1);
row.x_end_m = x(end);
row.x_cmd_end_m = x_cmd(end);
row.x_error_end_m = x(end) - x_cmd(end);
row.h_cmd_end_m = h_cmd(end);
row.h_deficit_end_m = h(end) - h_cmd(end);
row.rmse_h_actual_minus_cmd_m = sqrt(mean((h - h_cmd).^2, 'omitnan'));
row.rmse_theta_error_deg = sqrt(mean(sim.theta_error_deg(idx).^2, 'omitnan'));
row.mean_gamma_deg = mean(sim.gamma_deg(idx), 'omitnan');
row.mean_gamma_ref_deg = mean(sim.gamma_ref_deg(idx), 'omitnan');
row.mean_hdot_mps = mean(hdot(idx), 'omitnan');
row.mean_hdot_cmd_mps = mean(hdot_cmd(idx), 'omitnan');

pitch_delta = sim.pitch_delta(idx);
row.max_abs_pitch_delta = max(abs(pitch_delta), [], 'omitnan');
row.pitch_delta_sat_fraction = mean(abs(pitch_delta) >= 0.379, 'omitnan');
if isfield(sim, 'pitch_priority_active')
    row.pitch_priority_fraction = mean(sim.pitch_priority_active(idx), 'omitnan');
end

elevon_abs = max(abs(sim.elevon_deg(:, idx)), [], 1);
row.max_elevon_deg = max(elevon_abs, [], 'omitnan');
row.elevon_sat_fraction = mean(elevon_abs >= 29.5, 'omitnan');

pm = sim.pitch_moment_fraction(idx);
row.max_pitch_moment_fraction = max(pm, [], 'omitnan');
row.pitch_moment_sat_fraction = mean(pm >= 0.995, 'omitnan');

main_u = max(sim.main_u(:, idx), [], 1);
row.max_throttle = max(main_u, [], 'omitnan');
row.throttle_sat_fraction = mean(main_u >= 0.949, 'omitnan');

Va = sim.Va_mps(idx);
row.min_Va_mps = min(Va, [], 'omitnan');
row.mean_Va_mps = mean(Va, 'omitnan');
end

function v = get_metric_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end
