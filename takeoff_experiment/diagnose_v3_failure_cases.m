%% diagnose_v3_failure_cases.m
% Post-process normalized_v3 failed cases without changing solver/control.

clear; clc;

this_dir = fileparts(mfilename('fullpath'));
gj_dir = fileparts(this_dir);
root_dir = fullfile(gj_dir, 'results', 'reliability_sweep_normalized_v3');
out_dir = fullfile(root_dir, 'diagnostics');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

modes = {'fixedT', 'adaptiveT'};
cases = {'xf_35', 'xf_45', 'hf_8', 'hf_12'};
rows = struct([]);
case_judgments = struct([]);

for im = 1:numel(modes)
    mode_name = modes{im};
    for ic = 1:numel(cases)
        case_id = cases{ic};
        log_path = fullfile(root_dir, mode_name, 'cases', case_id, 'realtime_replan_shaped_log.mat');
        if ~exist(log_path, 'file')
            warning('Missing log: %s', log_path);
            continue;
        end
        S = load(log_path, 'cfg', 'sim', 'metrics');
        idx_start = nearest_time_index(S.sim.t, S.metrics.terminal_refine_start_time_s);
        idx_final = S.sim.terminal_idx;
        r1 = make_row(mode_name, case_id, 'terminal_refine_start', idx_start, S.cfg, S.sim, S.metrics);
        r2 = make_row(mode_name, case_id, 'final', idx_final, S.cfg, S.sim, S.metrics);
        rows = [rows; r1; r2]; %#ok<AGROW>
        case_judgments = [case_judgments; judge_case(mode_name, case_id, r1, r2, S.cfg, S.sim, S.metrics)]; %#ok<AGROW>
    end
end

diag_table = struct2table(rows);
judgment_table = struct2table(case_judgments);
writetable(diag_table, fullfile(out_dir, 'v3_failure_terminal_refine_diagnostics.csv'));
writetable(judgment_table, fullfile(out_dir, 'v3_failure_judgment.csv'));

disp(diag_table);
fprintf('\n===== Failure judgment =====\n');
disp(judgment_table);
fprintf('\nSaved: %s\n', fullfile(out_dir, 'v3_failure_terminal_refine_diagnostics.csv'));
fprintf('Saved: %s\n', fullfile(out_dir, 'v3_failure_judgment.csv'));

function idx = nearest_time_index(t, query_t)
if ~isfinite(query_t)
    idx = numel(t);
else
    [~, idx] = min(abs(t - query_t));
end
end

function row = make_row(mode_name, case_id, stage, idx, cfg, sim, metrics)
t = sim.t(idx);
x = sim.X(1, idx);
h = sim.h_m(idx);
Va = sim.Va_mps(idx);
[cmd, sat] = terminal_refine_command_at(t, x, h, Va, cfg);
[sat_duration, throttle_sat_duration, moment_sat_duration, elevon_sat_duration] = saturation_durations(sim);

row = struct();
row.mode_name = string(mode_name);
row.case_id = string(case_id);
row.stage = string(stage);
row.t = t;
row.T_task = cfg.plan.total_time_s;
row.tgo = cmd.tgo;
row.x = x;
row.h = h;
row.Va = Va;
row.x_err = cmd.x_err;
row.h_err = cmd.h_err;
row.Va_err = cmd.Va_err;
row.x_err_sign = sign_label(cmd.x_err);
row.h_err_sign = sign_label(cmd.h_err);
row.Va_err_sign = sign_label(cmd.Va_err);
row.x_over_xf = x / max(cfg.plan.target.x_f_m, eps);
row.h_over_hf = h / max(cfg.plan.target.h_f_m, eps);
row.Vx_cmd = cmd.Vx_cmd;
row.hdot_cmd = cmd.hdot_cmd;
row.Va_cmd = cmd.Va_cmd;
row.theta_cmd_deg = cmd.theta_cmd_deg;
row.Vx_cmd_saturated = sat.Vx;
row.Va_cmd_saturated = sat.Va;
row.theta_cmd_saturated = sat.theta;
row.mode = mode_label(sim.mode_id(idx));
row.terminal_refine_count = metrics.terminal_refine_count;
row.safety_recovery_count = metrics.safety_recovery_count;
row.max_throttle = metrics.max_throttle;
row.max_pitch_moment_frac = metrics.max_pitch_moment_fraction;
row.max_elevon_deg = metrics.max_abs_elevon_deg;
row.saturation_duration = sat_duration;
row.throttle_sat_duration = throttle_sat_duration;
row.moment_sat_duration = moment_sat_duration;
row.elevon_sat_duration = elevon_sat_duration;
end

function [cmd, sat] = terminal_refine_command_at(t, x_pos, h, Va_now, cfg)
x_target = cfg.plan.target.pf(1);
h_target = -cfg.plan.target.pf(3);
Va_target = cfg.plan.target.V_f_mps;
x_err = x_target - x_pos;
h_err = h_target - h;
Va_err = Va_target - Va_now;
tgo = max(cfg.plan.total_time_s - t, 0.5);

Vx_min = max(0.75 * Va_target, cfg.terminal_refine.Vx_min_mps);
Vx_max = min(1.25 * Va_target, cfg.terminal_refine.Vx_max_mps);
hdot_min = max(-0.4 * Va_target, cfg.terminal_refine.hdot_min_mps);
hdot_max = min(0.5 * Va_target, cfg.terminal_refine.hdot_max_mps);
Va_min = max(cfg.terminal_refine.Va_min_mps, Va_target - 1.0);
Va_max = min(cfg.terminal_refine.Va_max_mps, Va_target + 1.0);

Vx_raw = Va_target + cfg.terminal_refine.kx * x_err / tgo;
hdot_raw = cfg.terminal_refine.kh * h_err / tgo;
Vx_cmd = min(max(Vx_raw, Vx_min), Vx_max);
hdot_cmd = min(max(hdot_raw, hdot_min), hdot_max);
gamma_cmd = atan2(hdot_cmd, max(Vx_cmd, 3.0));
theta_raw_deg = rad2deg(gamma_cmd) + cfg.terminal_refine.alpha_trim_deg;
theta_cmd_deg = min(max(theta_raw_deg, cfg.terminal_refine.theta_min_deg), cfg.terminal_refine.theta_max_deg);
Va_raw = hypot(Vx_cmd, hdot_cmd) + cfg.terminal_refine.kV * Va_err;
Va_cmd = min(max(Va_raw, Va_min), Va_max);

cmd = struct('x_err', x_err, 'h_err', h_err, 'Va_err', Va_err, ...
    'tgo', tgo, 'Vx_cmd', Vx_cmd, 'hdot_cmd', hdot_cmd, ...
    'Va_cmd', Va_cmd, 'theta_cmd_deg', theta_cmd_deg);
sat = struct();
sat.Vx = abs(Vx_cmd - Vx_raw) > 1e-9;
sat.Va = abs(Va_cmd - Va_raw) > 1e-9;
sat.theta = abs(theta_cmd_deg - theta_raw_deg) > 1e-9;
end

function [sat_duration, throttle_sat_duration, moment_sat_duration, elevon_sat_duration] = saturation_durations(sim)
dt = median(diff(sim.t));
throttle_sat = any(sim.main_u >= 0.999, 1);
moment_sat = sim.pitch_moment_fraction >= 0.999;
elevon_sat = any(abs(sim.elevon_deg) >= 29.9, 1);
combined = throttle_sat | moment_sat | elevon_sat;
sat_duration = sum(combined) * dt;
throttle_sat_duration = sum(throttle_sat) * dt;
moment_sat_duration = sum(moment_sat) * dt;
elevon_sat_duration = sum(elevon_sat) * dt;
end

function label = mode_label(id)
labels = ["none", "normal", "safety_recovery", "task_recovery", "capture", "terminal_refine"];
id = max(0, min(round(id), 5));
label = labels(id + 1);
end

function out = sign_label(v)
if v > 1e-9
    out = "over";
elseif v < -1e-9
    out = "under";
else
    out = "zero";
end
end

function row = judge_case(mode_name, case_id, start_row, final_row, cfg, sim, metrics)
terminal_enter_ratio = start_row.t / max(start_row.T_task, eps);
final_abs_x = abs(final_row.x_err);
final_abs_h = abs(final_row.h_err);
final_abs_Va = abs(final_row.Va_err);

reasons = strings(0, 1);
if terminal_enter_ratio > 0.78 || start_row.x_over_xf > 0.88
    reasons(end + 1) = "进入偏晚";
end
if final_abs_x > 0.5 && abs(final_row.Va_err) <= 1.0 && ~final_row.Vx_cmd_saturated
    reasons(end + 1) = "x通道权重不足";
end
if final_abs_Va > 0.5 && final_row.Va_cmd_saturated
    reasons(end + 1) = "Va限幅太窄";
elseif final_abs_Va > 0.5
    reasons(end + 1) = "Va闭环不足";
end
if final_abs_h > 0.5 || final_row.theta_cmd_saturated || start_row.theta_cmd_saturated
    reasons(end + 1) = "theta/高度抢占";
end
if final_row.saturation_duration > 2.0 || metrics.safety_recovery_count > 40 ...
        || final_row.elevon_sat_duration > 2.0 || final_row.moment_sat_duration > 2.0
    reasons(end + 1) = "执行器跟踪问题";
end
if isempty(reasons)
    reasons(end + 1) = "未分类";
end

row = struct();
row.mode_name = string(mode_name);
row.case_id = string(case_id);
row.T_task = cfg.plan.total_time_s;
row.terminal_refine_start_t = start_row.t;
row.terminal_refine_start_tau = terminal_enter_ratio;
row.start_x_over_xf = start_row.x_over_xf;
row.start_h_over_hf = start_row.h_over_hf;
row.final_x_err = final_row.x_err;
row.final_h_err = final_row.h_err;
row.final_Va_err = final_row.Va_err;
row.terminal_refine_count = metrics.terminal_refine_count;
row.safety_recovery_count = metrics.safety_recovery_count;
row.saturation_duration = final_row.saturation_duration;
row.judgment = strjoin(unique(reasons, 'stable'), "+");
end
