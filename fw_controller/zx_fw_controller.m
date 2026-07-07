function [u, dbg] = zx_fw_controller(t, x, ref, param)
%ZX_FW_CONTROLLER Fixed-wing-mode controller for the real ZX model.
%
% Control structure:
%   airspeed/altitude/course outer loops -> roll/pitch/throttle commands
%   BY-style quaternion attitude loop -> desired moments
%   fixed-wing allocation -> main throttle + elevons

persistent u_prev
if isempty(u_prev) || t <= 0
    u_prev = [param.fw_throttle_trim * ones(8, 1);
              zeros(2, 1);
              param.fw_delta_ae_trim;
              param.fw_delta_ae_trim];
end

if isa(ref, 'function_handle')
    ref = ref(t);
end

x = x(:);
pe = x(1:3);
ve = x(4:6);
q_eb = x(7:10) / norm(x(7:10));
omega_b = x(11:13);
R_eb = quat2rotm(q_eb');
R_be = R_eb';

Va_b = R_be * (ve - param.wind(:));
Va = norm(Va_b);
ground_speed_xy = hypot(ve(1), ve(2));
if ground_speed_xy > 1e-6
    chi = atan2(ve(2), ve(1));
else
    eul_now = quat2eul(q_eb', 'ZYX');
    chi = eul_now(1);
end

h = -pe(3);
h_dot = -ve(3);
Va_d = get_scalar_ref_field(ref, 'Va_d', get_scalar_ref_field(ref, 'airspeed_d', param.fw_airspeed_trim));
h_d = get_scalar_ref_field(ref, 'h_d', get_scalar_ref_field(ref, 'altitude_d', h));
h_dot_d = get_scalar_ref_field(ref, 'h_dot_d', 0);
chi_d = get_scalar_ref_field(ref, 'chi_d', get_scalar_ref_field(ref, 'yaw_d', chi));

if isfield(ref, 'p_d')
    p_d = ref.p_d(:);
    if numel(p_d) >= 3
        h_d = -p_d(3);
    end
end

dt_main = param.fw_throttle_trim + param.fw_speed_kp * (Va_d - Va);
dt_main = min(max(dt_main, param.fw_throttle_min), param.fw_throttle_max);
if isfield(ref, 'throttle_d')
    dt_main = ref.throttle_d(1);
    dt_main = min(max(dt_main, param.fw_throttle_min), param.fw_throttle_max);
elseif isfield(ref, 'throttle_ff')
    dt_main = dt_main + ref.throttle_ff(1);
    dt_main = min(max(dt_main, param.fw_throttle_min), param.fw_throttle_max);
end

gamma_cmd = param.fw_alt_kp * (h_d - h) + param.fw_alt_kd * (h_dot_d - h_dot);
gamma_cmd = min(max(gamma_cmd, -param.fw_gamma_max), param.fw_gamma_max);
theta_cmd = param.fw_theta_trim + gamma_cmd;
if isfield(ref, 'theta_d')
    theta_cmd = ref.theta_d(1);
elseif isfield(ref, 'pitch_d')
    theta_cmd = ref.pitch_d(1);
end
theta_cmd = min(max(theta_cmd, param.fw_pitch_min), param.fw_pitch_max);

chi_err = wrap_to_pi_local(chi_d - chi);
phi_cmd = param.fw_course_kp * chi_err;
phi_cmd = min(max(phi_cmd, -param.fw_roll_max), param.fw_roll_max);

q_des = eul2quat([chi_d, theta_cmd, phi_cmd], 'ZYX')';
[m_des, att_dbg] = fw_attitude_control_law(q_eb, omega_b, q_des, zeros(3, 1), param);

[u, alloc_dbg] = zx_fw_actuator_allocation(dt_main, m_des, x, u_prev, param);
u_prev = u;

dbg.t = t;
dbg.Va = Va;
dbg.Va_b = Va_b;
dbg.h = h;
dbg.h_dot = h_dot;
dbg.chi = chi;
dbg.Va_d = Va_d;
dbg.h_d = h_d;
dbg.chi_d = chi_d;
dbg.dt_main = dt_main;
dbg.phi_cmd = phi_cmd;
dbg.theta_cmd = theta_cmd;
dbg.q_des = q_des;
dbg.m_des = m_des;
dbg.att = att_dbg;
dbg.alloc = alloc_dbg;
dbg.u = u;
end

function value = get_scalar_ref_field(ref, name, default_value)
if isfield(ref, name)
    value = ref.(name);
else
    value = default_value;
end
value = value(1);
end

function a = wrap_to_pi_local(a)
a = mod(a + pi, 2*pi) - pi;
end
