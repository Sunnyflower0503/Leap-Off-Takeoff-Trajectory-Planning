# ZX 固定翼模式控制框架

当前 `FW_control` 是固定翼模式控制框架，和 `MC_control` 面向同一个 ZX 六自由度模型。
模型本体仍保留在 `ZX` 根目录，固定翼控制只改变控制目标生成和执行机构分配方式。

## 控制思路

固定翼模式不再把位置误差直接映射为主推力方向，而是采用：

```text
空速 / 高度 / 航迹外环
        ↓
油门 / 期望俯仰角 / 期望滚转角
        ↓
BY 风格四元数姿态内环
        ↓
主桨对称推力 + 左右升降副翼
```

其中：

- 主桨安装角恢复为 `prop_angle = 0`，沿机体 `+X_b` 提供推进力；
- 翼尖桨固定关闭，控制输出中 `u(9:10) = [0; 0]`；
- 油门主要由空速误差控制；
- 高度误差生成期望俯仰角；
- 航迹角误差生成期望滚转角；
- 偏航不直接分配为 `Mz`，而是通过滚转转弯改变航迹；
- 舵面分配当前只分配 `Mx/My`，翼尖桨固定为 trim。

## 主要文件

- `fw_setup_paths.m`：添加模型根目录和 FW 控制目录到 MATLAB path。
- `init_param_zx_fw_ctrl.m`：固定翼模式控制参数。
- `zx_fw_controller.m`：固定翼主控制器。
- `fw_attitude_control_law.m`：BY 风格四元数姿态内环。
- `zx_fw_actuator_allocation.m`：固定翼模式执行机构分配。
- `zx_fw_trim_level.m`：固定翼近似平飞配平点搜索。
- `test_zx_fw_controller_smoke.m`：接口和有限性 smoke test。
- `test_zx_fw_level_flight_validation.m`：平飞、高度阶跃、航迹阶跃验证。
- `test_zx_fw_path_tracking.m`：固定翼路径跟踪验证，输出路径、误差、欧拉角、空速、高度、航迹、油门和舵面。
- `test_zx_fw_attitude_inner_loop.m`：固定翼 roll/pitch 姿态内环跟踪验证。

## 当前状态

当前已经加入 12 m/s 近似平飞配平：

- `theta ~= 0.367 deg`
- `dt_main ~= 0.4382`
- `delta_aeL = delta_aeR ~= 1.350 deg`

已通过：

- `test_zx_fw_controller_smoke`
- `test_zx_fw_level_flight_validation`
- `test_zx_fw_path_tracking`
- `test_zx_fw_attitude_inner_loop`

验证工况包括平飞保持、1 m 高度阶跃和 5 deg 航迹阶跃；三项中翼尖桨最大油门均为 0。
路径跟踪验证包括直线捕获、缓 S 路径和圆弧路径，输出图位于 `outputs/fw_path_tracking_outputs/`。
优化后的直线捕获 RMS 横向误差约 `0.0389 m`，缓 S 路径约 `0.1798 m`，圆弧路径约 `0.0703 m`。
内环验证包括 8 deg 滚转阶跃、3 deg 俯仰阶跃和组合姿态指令，输出图位于 `outputs/fw_inner_loop_outputs/`。
优化后最终姿态误差分别约 `0.1323 deg`、`0.0000 deg` 和 `0.0867 deg`。
后续若要扩大飞行包线，需要继续增加不同空速、爬升/下降和大航迹角变化下的配平与增益调度。
