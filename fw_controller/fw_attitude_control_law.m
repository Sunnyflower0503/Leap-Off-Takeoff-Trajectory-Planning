function [m_des, dbg] = fw_attitude_control_law(q, omega_b, q_des, omega_ff_b, param)
%FW_ATTITUDE_CONTROL_LAW BY-style quaternion attitude loop for FW mode.

persistent omega_err_int
if isempty(omega_err_int)
    omega_err_int = zeros(3, 1);
end

q = q(:) / norm(q);
q_des = q_des(:) / norm(q_des);
omega_b = omega_b(:);

if nargin < 4 || isempty(omega_ff_b)
    omega_ff_b = zeros(3, 1);
else
    omega_ff_b = omega_ff_b(:);
end

q_err = quatmultiply(quatconj(q_des'), q')';
if q_err(1) < 0
    q_err = -q_err;
end
q_err = q_err / norm(q_err);

theta = wrap_to_pi_local(2 * acos(max(min(q_err(1), 1), -1)));
if abs(theta) < 1e-10
    theta_vec = zeros(3, 1);
else
    theta_vec = theta * q_err(2:4) / sin(theta / 2);
end

omega_cmd_b = omega_ff_b - param.K_theta * theta_vec;
omega_cmd_b = sat(omega_cmd_b, -param.omega_cmd_max, param.omega_cmd_max);

omega_err = omega_b - omega_cmd_b;
omega_err_int = omega_err_int + omega_err * param.ctrl_dt;
omega_err_int = sat(omega_err_int, -param.omega_int_max, param.omega_int_max);

m_des = param.J * (-param.K_omega_p * omega_err ...
                   -param.K_omega_i * omega_err_int);
m_des = sat(m_des, -param.moment_max, param.moment_max);

dbg.q_err = q_err;
dbg.theta = theta;
dbg.theta_vec = theta_vec;
dbg.omega_cmd_b = omega_cmd_b;
dbg.omega_err = omega_err;
dbg.omega_err_int = omega_err_int;
end

function a = wrap_to_pi_local(a)
a = mod(a + pi, 2*pi) - pi;
end
