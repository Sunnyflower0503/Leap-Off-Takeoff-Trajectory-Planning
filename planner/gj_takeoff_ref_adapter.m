function [ref, dbg] = gj_takeoff_ref_adapter(ref_plan, k, x, param, adapter)
%GJ_TAKEOFF_REF_ADAPTER Convert takeoff plan samples to FW controller refs.
%
% The adapter is intentionally task-level: minimum-snap gives geometry and
% alpha/theta/Va schedules, while this function adds the throttle command
% needed by the high-AoA jump-takeoff phase.

% ref_plan 最小minimum snap起飞轨迹采样结果
% k 当前时间步索引
% x 13 维 FW 状态向量
% param 飞机参数
% adapter 可调节增益与参数
% ref 给FW控制器的参考指令
% dbg 调试信号

if nargin < 5 || isempty(adapter)
    adapter = struct();
end

x = x(:);
[~, ~, ~, Va_now] = local_flight_metrics(x, param); % 状态提取

% 生成的轨迹作为指令
ref = struct();
% 几何赋值到控制  目标位置，目标速度，目标高度，目标垂向速度
ref.p_d = ref_plan.sample.p(:, k);
ref.Va_d = max(ref_plan.Va_ref(k), get_field(adapter, 'Va_min_mps', 0));
ref.h_d = -ref_plan.sample.p(3, k);
ref.h_dot_d = -ref_plan.sample.v(3, k);
% 参考姿态角
ref.chi_d = get_field(adapter, 'chi_d', 0);
ref.theta_d = ref_plan.theta_ref_rad(k);
ref.alpha_d = ref_plan.alpha_ref_rad(k);
ref.gamma_d = ref_plan.gamma_ref_rad(k);
ref.phase_id = ref_plan.phase_id(k);
% 当前状态量
h = -x(3);
h_dot = -x(6);
% 误差计算
h_err = ref.h_d - h;
h_dot_err = ref.h_dot_d - h_dot;
speed_err = ref.Va_d - Va_now;
t = ref_plan.t(k);

base = get_field(adapter, 'throttle_base', 0.48);
h_gain = get_field(adapter, 'h_gain', 0.028);
h_dot_gain = get_field(adapter, 'h_dot_gain', 0.08);
Va_gain = get_field(adapter, 'Va_gain', 0.030);
boost_amp = get_field(adapter, 'boost_amp', 0.34);
boost_tau = get_field(adapter, 'boost_tau_s', 1.8);
use_throttle = get_field(adapter, 'use_throttle_adapter', true);

initial_boost = boost_amp * exp(-t / max(boost_tau, eps));
throttle_d = base + h_gain * h_err + h_dot_gain * h_dot_err ...
    + Va_gain * speed_err + initial_boost;
throttle_d = min(max(throttle_d, param.fw_throttle_min), param.fw_throttle_max);

if use_throttle
    ref.throttle_d = throttle_d;
end

dbg = struct();
dbg.h = h;
dbg.h_dot = h_dot;
dbg.Va = Va_now;
dbg.h_err = h_err;
dbg.h_dot_err = h_dot_err;
dbg.speed_err = speed_err;
dbg.initial_boost = initial_boost;
dbg.throttle_d = throttle_d;
end

function value = get_field(s, name, default_value)
if isfield(s, name)
    value = s.(name);
else
    value = default_value;
end
end

function [theta, alpha, gamma, Va] = local_flight_metrics(x, param)
q_eb = x(7:10) / norm(x(7:10));
eul = quat2eul(q_eb', 'ZYX');
theta = eul(2);     % 计算俯仰角
R_eb = quat2rotm(q_eb');
R_be = R_eb';
Va_b = R_be * (x(4:6) - param.wind(:));
Va = norm(Va_b);        % 计算真空速
alpha = atan2(Va_b(3), Va_b(1));    % 迎角
vh = hypot(x(4), x(5));
gamma = atan2(-x(6), max(vh, 1e-9));    % 爬升角
end
