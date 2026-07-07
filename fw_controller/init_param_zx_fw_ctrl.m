function param = init_param_zx_fw_ctrl()
%INIT_PARAM_ZX_FW_CTRL Fixed-wing-mode controller parameters for ZX.

param = init_param_zx();

param.control_mode = 'FW';
param.prop_angle = zeros(8, 1);            % 固定翼模式: 主桨沿 +X_b 推进

%% === 固定翼外环 ===
param.fw_airspeed_trim = 12.0;             % [m/s], 初始巡航目标
param.fw_throttle_trim = 0.438;
param.fw_throttle_min = 0.10;
param.fw_throttle_max = 1.00;
param.fw_speed_kp = 0.055;

param.fw_alt_kp = 0.08;                    % altitude -> flight-path/pitch
param.fw_alt_kd = 0.04;
param.fw_gamma_max = 25 * param.D2R;       % GJ: allow steep approach/takeoff tests
param.fw_pitch_min = -20 * param.D2R;
param.fw_pitch_max = 35 * param.D2R;
param.fw_theta_trim = 0.37 * param.D2R;

param.fw_course_kp = 1.2;                  % course error -> roll command
param.fw_roll_max = 35 * param.D2R;

%% === BY 四元数姿态内环，按固定翼模式限幅 ===
param.K_theta   = diag([8.0, 7.5, 0.2]);
param.K_omega_p = diag([10.0, 10.0, 0.2]);
param.K_omega_i = diag([0.0, 0.0, 0.0]);
param.omega_cmd_max = [2.0; 1.8; 0.3];
param.att_ff_max = [1.0; 1.0; 0.2];
param.omega_int_max = [0.3; 0.3; 0.1];
param.moment_max = [2.2; 2.2; 0.0];        % 固定翼外环用滚转转弯，不直接控偏航力矩

%% === 舵面分配 ===
param.fw_alloc_lambda = 1e-5;
param.fw_alloc_fd_step = 0.5 * param.D2R;
param.fw_alloc_du_max = 8 * param.D2R;
param.fw_alloc_weights = diag([2.0, 2.0]);
param.fw_addprop_trim = [0; 0];            % 固定翼模式下翼尖桨关闭
param.fw_delta_ae_trim = 1.35 * param.D2R;

%% === GJ 大迎角实验: 前后主桨差动辅助俯仰控制 ===
param.fw_pitch_throttle_enable = true;
param.fw_pitch_throttle_front_idx = 1:4;   % ZX 8桨前组; 若用4通道13/24逻辑可改成 [1 3]
param.fw_pitch_throttle_rear_idx = 5:8;    % ZX 8桨后组; 若用4通道13/24逻辑可改成 [2 4]
param.fw_pitch_throttle_fd_step = 0.02;
param.fw_pitch_throttle_du_max = 0.18;
param.fw_pitch_throttle_priority_enable = true;
param.fw_pitch_throttle_priority_moment_frac = 0.55;
param.fw_pitch_throttle_priority_elevon_frac = 0.80;
param.fw_pitch_throttle_priority_gain = 0.85;
param.fw_alloc_weights = diag([2.0, 3.0]);

end
