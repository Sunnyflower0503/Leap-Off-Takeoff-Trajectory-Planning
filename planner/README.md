# GJ Planner

本目录用于实现固定翼大迎角起飞和陡降轨迹规划器。

当前已经建立第一版 minimum-snap 核心和大迎角跃升/起飞任务层。

## 目标

生成可供 `GJ/fw_controller` 跟踪、并可由 `GJ/model` 验证的大迎角起飞和陡降候选轨迹。

规划器不做通用平飞路径规划，优先服务两个任务：

1. 固定翼大迎角起飞。
2. 大角度下滑/flare/着陆进近。

## 建议文件

```text
gj_solve_min_snap.m       # 已建: 固定时间 7 阶 minimum-snap 求解器
gj_eval_traj.m            # 已建: 轨迹采样 p/v/a/j/snap
gj_lookup_high_aoa_trim.m # 已建: 从配平搜索结果读取目标迎角配平点
gj_takeoff_problem.m      # 已建: 大迎角跃升/起飞任务定义
gj_make_ref_schedule.m    # 已建: theta/Va/gamma/alpha 参考调度
gj_takeoff_ref_adapter.m  # 已建: 起飞任务参考转 FW 控制器 ref/throttle_d
gj_steep_approach_problem.m
gj_time_scale_search.m
```

## 数据流

```text
mission parameters
        ↓
phase constraints
        ↓
minimum-snap trajectory
        ↓
alpha/Va/gamma/theta reference schedule
        ↓
model feasibility check
        ↓
controller tracking test
```

第一版生成可采样的 `p/v/a/j/snap` 和任务参考 `alpha_ref/theta_ref/Va_ref/gamma_ref/phase_id`。

## 当前状态

已建立 minimum-snap 核心：

- `gj_solve_min_snap.m`
- `gj_eval_traj.m`
- `gj_lookup_high_aoa_trim.m`
- `gj_takeoff_problem.m`
- `gj_make_ref_schedule.m`
- `gj_takeoff_ref_adapter.m`

对应 smoke test：

```text
GJ/tests/test_min_snap_core.m
GJ/tests/test_takeoff_high_aoa_openloop.m
```

## 当前起飞任务定义

当前默认任务是 45 deg 无滑跑两阶段大迎角跃升：

```text
初始: 地面支撑, theta = 45 deg
跃升段: 约 35 m 内到 h = 10 m
转平段: 保持高度附近并加速到 Va = 10 m/s
末端: gamma = 0 deg, alpha/theta = 5 deg
```

注意：minimum-snap 只保证多项式平滑，不会自动保证固定翼动力学可行。旧版只放少量 waypoint 时会出现 S 型/过大航迹角问题；现在 `gj_takeoff_problem.m` 使用单调高度 waypoint，`gj_make_ref_schedule.m` 生成姿态/迎角/速度调度，`gj_takeoff_ref_adapter.m` 再按高度、爬升率和速度误差生成 `throttle_d`。

当前 open-loop 检查已经加入硬约束：x 单调、高度单调、不越过 20 m、航迹角不过大、迎角不变为非正值。
