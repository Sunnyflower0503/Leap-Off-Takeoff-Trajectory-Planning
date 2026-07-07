%% diagnose_support_angle_tracking_after_1s.m
% Diagnose why actual closed loop lags preview/command after 1 s for
% selected initial support pitch angles.

clear; clc;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
result_dir = fullfile(gj_dir, 'results', 'initial_support_angle_envelope_relaxed_v4');
theta_set = [30, 35, 40];

rows = repmat(empty_row(), numel(theta_set), 1);

for i = 1:numel(theta_set)
    theta0 = theta_set(i);
    log_file = fullfile(result_dir, 'closedloop_cases', ...
        sprintf('theta_%02.0fdeg', theta0), 'realtime_replan_shaped_log.mat');
    saved = load(log_file, 'sim', 'metrics');
    sim = saved.sim;
    metrics = saved.metrics;
    rows(i) = diagnose_case(theta0, sim, metrics);
end

summary = struct2table(rows);
out_file = fullfile(result_dir, 'support_angle_tracking_after_1s_diagnostics.csv');
writetable(summary, out_file);
disp(summary);
fprintf('Saved: %s\n', out_file);

function row = empty_row()
row = struct();
row.theta_initial_deg = NaN;
row.tracking_success = false;
row.t_start_s = 1.0;
row.max_abs_h_actual_minus_cmd_m_after1 = NaN;
row.max_abs_h_actual_minus_kkt_m_after1 = NaN;
row.rmse_h_actual_minus_cmd_m_after1 = NaN;
row.rmse_h_actual_minus_kkt_m_after1 = NaN;
row.max_abs_theta_error_deg_after1 = NaN;
row.mean_abs_theta_error_deg_after1 = NaN;
row.max_elevon_deg_after1 = NaN;
row.elevon_sat_fraction_after1 = NaN;
row.max_pitch_moment_fraction_after1 = NaN;
row.pitch_moment_sat_fraction_after1 = NaN;
row.max_throttle_after1 = NaN;
row.throttle_sat_fraction_after1 = NaN;
row.max_abs_pitch_throttle_delta_after1 = NaN;
row.pitch_throttle_delta_sat_fraction_after1 = NaN;
row.pitch_throttle_priority_fraction_after1 = NaN;
row.mean_front_throttle_after1 = NaN;
row.mean_rear_throttle_after1 = NaN;
row.mean_front_minus_rear_throttle_after1 = NaN;
row.front_throttle_sat_fraction_after1 = NaN;
row.rear_throttle_floor_fraction_after1 = NaN;
row.min_Va_after1_mps = NaN;
row.mean_Va_after1_mps = NaN;
row.mode_normal_count_after1 = NaN;
row.mode_safety_recovery_count_after1 = NaN;
row.mode_task_recovery_count_after1 = NaN;
row.mode_capture_count_after1 = NaN;
row.mode_terminal_refine_count_after1 = NaN;
row.reject_count_after1 = NaN;
row.validator_fail_count_after1 = NaN;
row.first_large_h_error_time_s = NaN;
row.first_elevon_sat_time_s = NaN;
row.first_pitch_moment_sat_time_s = NaN;
row.first_task_recovery_time_s = NaN;
end

function row = diagnose_case(theta0, sim, metrics)
row = empty_row();
row.theta_initial_deg = theta0;
row.tracking_success = logical(get_scalar(metrics, 'tracking_success'));

t = sim.t(:).';
idx = t >= 1.0 & t <= sim.t(sim.terminal_idx) + 1e-9;

h_actual = sim.h_m(idx);
h_cmd = sim.cmd_h_ref_m(idx);
h_kkt = sim.kkt_preview_h_ref_m(idx);
h_err_cmd = h_actual - h_cmd;
h_err_kkt = h_actual - h_kkt;
row.max_abs_h_actual_minus_cmd_m_after1 = max(abs(h_err_cmd), [], 'omitnan');
row.max_abs_h_actual_minus_kkt_m_after1 = max(abs(h_err_kkt), [], 'omitnan');
row.rmse_h_actual_minus_cmd_m_after1 = sqrt(mean(h_err_cmd.^2, 'omitnan'));
row.rmse_h_actual_minus_kkt_m_after1 = sqrt(mean(h_err_kkt.^2, 'omitnan'));

theta_err = sim.theta_error_deg(idx);
row.max_abs_theta_error_deg_after1 = max(abs(theta_err), [], 'omitnan');
row.mean_abs_theta_error_deg_after1 = mean(abs(theta_err), 'omitnan');

elevon_abs = max(abs(sim.elevon_deg(:, idx)), [], 1);
row.max_elevon_deg_after1 = max(elevon_abs, [], 'omitnan');
row.elevon_sat_fraction_after1 = mean(elevon_abs >= 29.5, 'omitnan');

pm = sim.pitch_moment_fraction(idx);
row.max_pitch_moment_fraction_after1 = max(pm, [], 'omitnan');
row.pitch_moment_sat_fraction_after1 = mean(pm >= 0.995, 'omitnan');

main_u = max(sim.main_u(:, idx), [], 1);
row.max_throttle_after1 = max(main_u, [], 'omitnan');
row.throttle_sat_fraction_after1 = mean(main_u >= 0.949, 'omitnan');

if isfield(sim, 'pitch_delta')
    pitch_delta = sim.pitch_delta(idx);
    row.max_abs_pitch_throttle_delta_after1 = max(abs(pitch_delta), [], 'omitnan');
    row.pitch_throttle_delta_sat_fraction_after1 = mean(abs(pitch_delta) >= 0.279, 'omitnan');
end
if isfield(sim, 'pitch_priority_active')
    row.pitch_throttle_priority_fraction_after1 = mean(sim.pitch_priority_active(idx), 'omitnan');
end
front_u = mean(sim.main_u(1:4, idx), 1);
rear_u = mean(sim.main_u(5:8, idx), 1);
row.mean_front_throttle_after1 = mean(front_u, 'omitnan');
row.mean_rear_throttle_after1 = mean(rear_u, 'omitnan');
row.mean_front_minus_rear_throttle_after1 = mean(front_u - rear_u, 'omitnan');
row.front_throttle_sat_fraction_after1 = mean(front_u >= 0.949, 'omitnan');
row.rear_throttle_floor_fraction_after1 = mean(rear_u <= 0.101, 'omitnan');

Va = sim.Va_mps(idx);
row.min_Va_after1_mps = min(Va, [], 'omitnan');
row.mean_Va_after1_mps = mean(Va, 'omitnan');

mode = sim.mode_id(idx);
row.mode_normal_count_after1 = sum(mode == 1);
row.mode_safety_recovery_count_after1 = sum(mode == 2);
row.mode_task_recovery_count_after1 = sum(mode == 3);
row.mode_capture_count_after1 = sum(mode == 4);
row.mode_terminal_refine_count_after1 = sum(mode == 5);
row.reject_count_after1 = sum(sim.plan_reject(idx));
row.validator_fail_count_after1 = sum(sim.validator_fail(idx));

t_idx = t(idx);
row.first_large_h_error_time_s = first_time(t_idx, abs(h_err_cmd) >= 0.5);
row.first_elevon_sat_time_s = first_time(t_idx, elevon_abs >= 29.5);
row.first_pitch_moment_sat_time_s = first_time(t_idx, pm >= 0.995);
row.first_task_recovery_time_s = first_time(t_idx, mode == 3);
end

function t0 = first_time(t, mask)
idx = find(mask, 1, 'first');
if isempty(idx)
    t0 = NaN;
else
    t0 = t(idx);
end
end

function v = get_scalar(s, name)
if isstruct(s) && isfield(s, name) && isscalar(s.(name))
    v = s.(name);
else
    v = NaN;
end
end
