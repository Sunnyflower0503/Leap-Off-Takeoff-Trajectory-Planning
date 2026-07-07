# GJ Fixed-Wing Controller Copy

本目录是 `ZX/FW_control` 的实验副本，用于大迎角起飞和陡降轨迹跟踪控制器微调。

## 内容

- `init_param_zx_fw_ctrl.m`：固定翼控制参数。
- `zx_fw_controller.m`：固定翼控制器入口。
- `fw_attitude_control_law.m`：四元数姿态内环。
- `zx_fw_actuator_allocation.m`：固定翼模式执行机构分配。
- `zx_fw_trim_level.m`：近似平飞配平工具。
- `fw_setup_paths.m`：GJ 实验路径设置。
- `test_zx_fw_*.m`：从 ZX 复制来的原始固定翼测试脚本。

## 当前状态

已通过 `GJ/tests/verify_gj_model_fw_copy.m` 的 smoke 验证：

- `zx_fw_controller` 解析到本目录副本。
- 控制器与 `GJ/model/tandem_zx_dynamics.m` 可以联合运行。
- 2 秒固定翼 smoke test 中状态和输入保持 finite。

验证输出位于：

```text
GJ/results/fw_controller_validation/
```

## 后续改造方向

原控制器参数面向 12 m/s 附近平飞，存在小角度限制：

- `fw_gamma_max`
- `fw_pitch_min`
- `fw_pitch_max`

大迎角起飞和陡降任务需要在本目录副本中建立任务级 reference scheduler，使控制器能接收并跟踪：

```matlab
ref.theta_d
ref.Va_d
ref.gamma_d
ref.h_d
ref.h_dot_d
ref.phase_id
```

后续优先复用姿态内环和执行机构分配，逐步改造外环参考生成逻辑。
