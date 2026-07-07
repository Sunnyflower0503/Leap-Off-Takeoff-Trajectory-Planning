# 大角度跃升起飞轨迹约束搜索

本目录用于寻找可实时重规划复用的 minimum-snap 约束模板。

当前主线不是寻找一条固定离线轨迹，而是通过开环大量扫参，确定一组合理的物理约束，使实时解算时从当前状态到目标状态得到的 `p-v-a-j-s` 曲线自然符合跃升起飞过程。

## 主入口

### `run_takeoff_constrained_openloop.m`

无中间航路点的约束 minimum-snap 开环搜索。

运行方式：

```matlab
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ\takeoff_experiment\run_takeoff_constrained_openloop.m')
```

输出目录：

```text
GJ/results/takeoff_constrained_openloop/
```

主要输出：

```text
takeoff_constrained_openloop_summary.csv
takeoff_constrained_openloop_log.mat
figures/best_constrained_openloop.png
```

### `run_realtime_replan_closedloop.m`

伪实时重规划闭环验证。该脚本不再提前固定整条参考轨迹，而是在闭环仿真中按固定周期重新调用：

```matlab
gj_replan_takeoff_min_snap()
```

每次从当前 6DOF 状态重新规划到同一个终端状态，并只取最新规划的第一拍指令给固定翼控制器。

运行方式：

```matlab
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ\takeoff_experiment\run_realtime_replan_closedloop.m')
```

输出目录：

```text
GJ/results/takeoff_realtime_replan/
```

## 当前方法

轨迹由单段 9 阶 minimum-snap 多项式生成。手动中间航路点已经不再作为主线方法使用。

形式为：

```text
当前状态 + 目标状态 + 物理约束
    -> constrained minimum-snap QP
    -> p(t), v(t), a(t), j(t), snap(t)
    -> Va_ref / theta_ref / throttle_est 等控制参考
```

## 当前路径规划具体条件

坐标采用 NED 表达，前向为 `x`，高度为 `h=-z`。当前阶段使用单段 9 阶多项式，不设置中间航路点。

当前最优候选的起点条件：

```text
p0                 [0, 0, 0] m
v0                 [0, 0, 0] m/s
theta_initial      40 deg
release thrust acc 22 m/s^2
a0_x               22*cos(40deg) = 16.86 m/s^2
a0_h               22*sin(40deg)-g = 4.33 m/s^2
a0_NED             [16.86, 0, -4.33] m/s^2
j0                 [0, 0, 0] m/s^3
```

当前最优候选的终点条件：

```text
pf                 [40, 0, -10] m
终点前向距离       40 m
终点高度           10 m
vf                 [10, 0, 0] m/s
af                 [2, 0, 0] m/s^2
jf                 [0, 0, 0] m/s^3，作为软目标
总时间             5.0 s
```

当前求解器约束：

```text
poly_order                  9
enforce_end_accel           true
n_check                     120
gamma_max_deg               65
x_monotonic                 true
h_monotonic                 true
vx >= 0                     全程采样硬约束
h_dot >= 0                  全程采样硬约束
vx >= 8 m/s                 t/T >= 0.6 后采样硬约束
h_upper_progress_enable     true
h_upper_progress_tau        0.85
h_upper_progress_ratio      0.95
h_upper_progress_power      0.55
h_upper_margin              0.25 m
ax_min_initial              0
ax_min_frac                 0.12
slack_weight                1e5
```

高度走廊当前为软约束，其中高度下界为：

```matlab
h_lower(t) = h_f * (t/T)^h_shape_p
```

当前最优候选取：

```text
h_shape_p = 1.1
```

高度上界为随时间抬升的进度上界：在 `t/T=0.85` 前逐步抬升到约 `0.95 h_f`，之后允许进入终点高度附近。这条约束用于避免“先到高度、后定高调姿”的路径形状。

## 主要扫参量

当前开环搜索主要扫：

```text
x_f_m              目标前向距离
h_f_m              目标高度
V_f_mps            终端速度
a_x_f_mps2         终端前向加速度硬约束
a_h_f_mps2         终端竖直加速度硬约束
t_total_s          总时间
h_shape_p          高度下界形状参数
gamma_max_deg      最大航迹角约束
```

当前推荐扫参范围较保守，避免用过大的终端加速度把轨迹硬顶出来：

```text
x_f_m              40 / 44 m
h_f_m              10 / 12 m
V_f_mps            10 m/s
a_x_f_mps2         2 / 3 m/s^2
t_total_s          5.0 / 5.5 s
h_shape_p          0.9 / 1.0 / 1.1
gamma_max_deg      65 deg
```

`h_shape_p` 替代旧方法中的中间高度航路点，用于描述高度下界：

```matlab
h_lower(t) = h_f * (t/T)^p
```

同时使用高度进度上界，避免轨迹过早到达目标高度后进入定高调姿阶段：

```text
t/T <= 0.85 时，高度上界逐步抬升到约 0.95 h_f
t/T > 0.85 后，允许逐步接近终点高度
```

## 约束分层

硬约束：

```text
起点/终点位置
起点 v/a/j
终点速度
终点加速度
最大航迹角
x 单调前进
h 单调上升
采样点 vx >= 0
采样点 h_dot >= 0
后期采样点 vx >= 8 m/s
高度进度上界
```

软约束：

```text
高度走廊
初段前向加速度非负
终点 jerk 目标
```

软约束允许 slack，但 slack 会被强烈惩罚。`x/h` 单调性不应依赖 slack 放过。

## 评价指标

开环结果先看：

```text
pass
fail_reason
score
qp_max_slack
qp_hard_ineq_max_violation
snap_cost
final_Va_margin_mps
late_Va_margin_mps
height_at_half_ratio
height_at_75_ratio
height_at_80_ratio
throttle_margin
pitch_moment_margin
```

合理约束应满足：

```text
x/h 单调
slack 尽量小
snap/jerk/加速度平滑
后期速度有余量
高度不要过早到顶，也不要拖到最后才爬升
油门和舵面/力矩有余量
姿态变化符合 40 -> 60/65 -> 8/10 deg 的跃升过程
```

## 当前阶段结果

最近一次有效结果已经解决了 3-4 s 空速塌陷的问题。当前较合理候选为：

```text
x_f_m              40
h_f_m              10
V_f_mps            10
a_x_f_mps2         2
a_h_f_mps2         0
t_total_s          5.0
h_shape_p          1.1
gamma_max_deg      65
```

对应关键指标：

```text
min_late_Va_ref_mps     约 8.01
height_at_half_ratio    约 0.68
height_at_75_ratio      约 0.79
height_at_80_ratio      约 0.85
max_gamma_deg           约 26.7
max_throttle_est        约 1.0
max_pitch_moment_fraction 约 0.34
```

严格 `pass` 仍会因为高度下界 slack 和 75% 高度阈值略保守而未通过，但从轨迹形状看已具备阶段合理性：后期速度不再塌陷，高度进度也不再过早贴顶。

该候选已经做过一次 6DOF 固定翼闭环跟踪验证：

```text
tracking_success          true
final_altitude_error_m    约 0.49
max_abs_altitude_error_m  约 2.36
final_x_error_m           约 -0.40
max_abs_x_error_m         约 2.54
final_Va_mps              约 10.06
max_abs_theta_error_deg   约 4.18
liftoff_time_s            约 0.78
```

闭环验证输出位于：

```text
GJ/results/takeoff_constrained_closedloop/
```

## 实时重规划原型

当前已经搭建第一版实时解算接口：

```text
GJ/planner/gj_takeoff_constraint_template.m
GJ/planner/gj_replan_takeoff_min_snap.m
GJ/takeoff_experiment/run_realtime_replan_closedloop.m
```

实时重规划流程为：

```text
当前 6DOF 状态
    -> 提取 p/v/a/theta
    -> 用当前状态作为九阶 minimum-snap 起点
    -> 用固定终端过渡状态作为九阶 minimum-snap 终点
    -> 在线快速 KKT 映射重新生成单段 9 阶轨迹
    -> 只取 preview_t 附近第一拍 p/v/a/gamma/alpha/theta/Va
    -> 生成 ref 给 zx_fw_controller
    -> 动力学推进一个控制周期
```

当前在线实时核不再直接使用带大量采样不等式的 QP。离线开环阶段仍用约束 QP 来确定合理模板和边界；在线阶段采用 `gj_solve_min_snap_endpoint_fast.m`：

```text
poly_order              9
hard endpoint           p0/v0/a0/j0 -> pf/vf/af/jf
solver                  normalized-time cached KKT coefficient map
online inequality QP    disabled
command_preview_s       0.05
min_horizon_s           0.4
command_speed_floor     8 m/s
```

该做法的含义是：约束合理性主要由离线约束 QP 和模板筛选保证；在线只做毫秒级端点重解，并依靠闭环反馈修正跟踪误差。这样牺牲了在线逐点不等式严格检查，换取实时可用的计算速度。

最新一次 6DOF 实时重规划闭环结果：

```text
replan_interval_s       0.20
replan_count            31
poly_order              9
final_altitude_error_m  约 2.23
final_x_error_m         约 0.09
final_Va_mps            约 8.29
final_theta_deg         约 -5.82
mean_total_time_s       约 0.00157
max_total_time_s        约 0.00274
mean_solve_time_s       约 0.00061
max_solve_time_s        约 0.00151
tracking_success        true
```

为了让 MATLAB 仿真统计接近真实在线部署，脚本在正式闭环前会对多个代表性剩余时域做一次预热，避免把解释器/JIT 初始化抖动计入实时循环。闭环适配器中高度误差和垂向速度误差的油门修正也已增强，用于避免快速等式核在末段高度收敛不足。

历史上测试过 `n_check=16` 的在线约束 QP，闭环可成功但平均总耗时约 0.23 s；继续降采样或 active-set 虽能变快，但约束质量和闭环结果不稳定。因此当前主线暂定为：离线约束 QP 找模板，在线九阶快速 KKT 解算。

## 历史路线

旧的中间航路点、端点-only、terminal sweep、auto search 等脚本已经从当前工作区删除。相关状态已保存在 Git 历史中。
