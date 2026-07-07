function [u, dbg] = zx_fw_actuator_allocation(dt_main, m_req_b, x, u_prev, param)
%ZX_FW_ACTUATOR_ALLOCATION Fixed-wing mode allocation.
%
% Main rotors provide forward thrust.  In the GJ high-AoA copy, front/rear
% main-throttle differential can also assist pitch moment allocation.
% Elevons still allocate roll/pitch moments.  Yaw is handled by the
% outer-loop course-to-roll logic, so direct yaw moment is not allocated.

if nargin < 4 || isempty(u_prev)
    u_prev = [dt_main * ones(8, 1);
              zeros(2, 1);
              param.fw_delta_ae_trim;
              param.fw_delta_ae_trim];
else
    u_prev = u_prev(:);
end

dt_main = min(max(dt_main, param.fw_throttle_min), param.fw_throttle_max);
u_main = dt_main * ones(8, 1);
u_add = zeros(2, 1);                       % FW mode: wingtip addprops are off
dae = u_prev(11:12);
dae = sat(dae, param.delta_ae_lim(1), param.delta_ae_lim(2));

target = m_req_b(1:2);
fd_step = param.fw_alloc_fd_step;
du_max = param.fw_alloc_du_max;
lambda = param.fw_alloc_lambda;
W = param.fw_alloc_weights;

m0 = total_roll_pitch_moment(dae, u_main, x, param);
B = zeros(2, 2);
for i = 1:2
    dp = dae;
    dp(i) = min(dp(i) + fd_step, param.delta_ae_lim(2));
    denom = dp(i) - dae(i);
    if denom <= 1e-12
        dm = dae;
        dm(i) = max(dm(i) - fd_step, param.delta_ae_lim(1));
        denom = dae(i) - dm(i);
        if denom > 1e-12
            B(:, i) = (m0 - total_roll_pitch_moment(dm, u_main, x, param)) / denom;
        end
    else
        B(:, i) = (total_roll_pitch_moment(dp, u_main, x, param) - m0) / denom;
    end
end

B_full = B;
use_pitch_throttle = isfield(param, 'fw_pitch_throttle_enable') && param.fw_pitch_throttle_enable;
B_dt = [];
if use_pitch_throttle
    dt_step = param.fw_pitch_throttle_fd_step;
    u_pitch = apply_pitch_throttle_delta(u_main, dt_step, param);
    denom = signed_pitch_delta(u_pitch, u_main, param);
    if abs(denom) > 1e-12
        B_dt = (total_roll_pitch_moment(dae, u_pitch, x, param) - m0) / denom;
    else
        B_dt = zeros(2, 1);
    end
    B_full = [B, B_dt];
end

err = target - m0;
pitch_throttle_delta = 0;
pitch_priority_active = false;
if use_pitch_throttle && should_prioritize_pitch_throttle(target, dae, param) ...
        && numel(B_dt) >= 2 && abs(B_dt(2)) > 1e-9
    pitch_priority_active = true;
    priority_gain = get_param_default(param, 'fw_pitch_throttle_priority_gain', 0.85);
    pitch_delta_pre = priority_gain * err(2) / B_dt(2);
    pitch_delta_pre = sat(pitch_delta_pre, ...
        -param.fw_pitch_throttle_du_max, param.fw_pitch_throttle_du_max);
    u_main = apply_pitch_throttle_delta(u_main, pitch_delta_pre, param);
    pitch_throttle_delta = signed_pitch_delta(u_main, dt_main * ones(8, 1), param);
    m0 = total_roll_pitch_moment(dae, u_main, x, param);
    err = target - m0;
end

A = W * B_full;
b = W * err;
delta_alloc = (A' * A + lambda * eye(size(B_full, 2))) \ (A' * b);
d_dae = sat(delta_alloc(1:2), -du_max, du_max);
dae = sat(dae + d_dae, param.delta_ae_lim(1), param.delta_ae_lim(2));

if use_pitch_throttle
    pitch_delta_remain = sat(delta_alloc(3), ...
        -(param.fw_pitch_throttle_du_max - abs(pitch_throttle_delta)), ...
        param.fw_pitch_throttle_du_max - abs(pitch_throttle_delta));
    pitch_throttle_delta = pitch_throttle_delta + pitch_delta_remain;
    u_main = apply_pitch_throttle_delta(dt_main * ones(8, 1), pitch_throttle_delta, param);
end

u = [u_main; u_add; dae];

dbg.target_mxy = target;
dbg.actual_mxy = total_roll_pitch_moment(dae, u_main, x, param);
dbg.err_mxy = dbg.target_mxy - dbg.actual_mxy;
dbg.B = B_full;
dbg.dt_main = dt_main;
dbg.u_main = u_main;
dbg.pitch_throttle_delta = pitch_throttle_delta;
dbg.pitch_priority_active = pitch_priority_active;
dbg.delta_ae = dae;
dbg.note = 'GJ FW mode: elevon Mx/My allocation plus prioritized front/rear throttle pitch assist.';
end

function mxy = total_roll_pitch_moment(dae, u_main, x, param)
q_eb = x(7:10) / norm(x(7:10));
R_eb = quat2rotm(q_eb');
[~, m_r] = tandem_rotor_fm([u_main(:); 0; 0], x(4:6), R_eb, param);
[~, m_a] = tandem_aero_fm(x(4:6), R_eb, x(11:13), dae(1), dae(2), u_main, param);
mxy = (m_r + m_a);
mxy = mxy(1:2);
end

function u_main = apply_pitch_throttle_delta(u_main, delta, param)
front_idx = param.fw_pitch_throttle_front_idx;
rear_idx = param.fw_pitch_throttle_rear_idx;
u_main(front_idx) = u_main(front_idx) + delta;
u_main(rear_idx) = u_main(rear_idx) - delta;
u_main = sat(u_main, param.fw_throttle_min, param.fw_throttle_max);
end

function d = signed_pitch_delta(u_pitch, u_base, param)
front_idx = param.fw_pitch_throttle_front_idx;
rear_idx = param.fw_pitch_throttle_rear_idx;
d_front = mean(u_pitch(front_idx) - u_base(front_idx));
d_rear = mean(u_base(rear_idx) - u_pitch(rear_idx));
d = 0.5 * (d_front + d_rear);
end

function yes = should_prioritize_pitch_throttle(target, dae, param)
if isfield(param, 'fw_pitch_throttle_priority_enable') ...
        && ~param.fw_pitch_throttle_priority_enable
    yes = false;
    return;
end
moment_frac_trigger = get_param_default(param, ...
    'fw_pitch_throttle_priority_moment_frac', 0.55);
elevon_frac_trigger = get_param_default(param, ...
    'fw_pitch_throttle_priority_elevon_frac', 0.80);
pitch_frac = abs(target(2)) / max(abs(param.moment_max(2)), eps);
elevon_limit = max(abs(param.delta_ae_lim(:)));
elevon_frac = max(abs(dae(:))) / max(elevon_limit, eps);
yes = pitch_frac >= moment_frac_trigger || elevon_frac >= elevon_frac_trigger;
end

function v = get_param_default(param, name, default_value)
if isfield(param, name) && ~isempty(param.(name))
    v = param.(name);
else
    v = default_value;
end
end
