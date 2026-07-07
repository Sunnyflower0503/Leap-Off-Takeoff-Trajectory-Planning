# GJ Tests

本目录存放 GJ 专项实验的 MATLAB 验证脚本。

## 已有脚本

### `verify_gj_model_fw_copy.m`

验证 `GJ/model` 和 `GJ/fw_controller` 是否能独立运行。

验证内容：

- MATLAB 路径解析是否指向 GJ 副本；
- 大迎角气动扫描；
- 地面接触/离地 sanity test；
- 固定翼控制器 smoke test。

运行方式：

```matlab
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ\tests\verify_gj_model_fw_copy.m')
```

### `test_min_snap_core.m`

验证 `GJ/planner/gj_solve_min_snap.m` 和 `GJ/planner/gj_eval_traj.m` 的基础可用性。

输出目录：

```text
GJ/results/planner_core/
```

### `test_takeoff_high_aoa_openloop.m`

第一版大迎角跃升/起飞任务层开环检查。它使用 `GJ/planner/gj_takeoff_problem.m` 生成 30 deg 目标迎角轨迹，并输出 `theta/Va/gamma/alpha` 参考调度。

输出目录：

```text
GJ/results/takeoff_high_aoa/openloop/
```

### `test_takeoff_high_aoa_fw_closedloop.m`

将大迎角跃升轨迹接入 `GJ/fw_controller` 和 `GJ/model` 做 6DOF 闭环 smoke test。当前脚本默认测试无滑跑 `45 deg` 起跳到 `10 m` 高度，并调用 `GJ/planner/gj_takeoff_ref_adapter.m` 生成任务级 `throttle_d`。

输出目录：

```text
GJ/results/takeoff_high_aoa/closedloop_fw/
```

### `sweep_takeoff_high_aoa_adapter.m`

对 45 deg 跃升起飞做路径/adapter 联合扫描，比较不同 `jump_distance/range/t_total` 和 `throttle_base/h_gain/h_dot_gain/boost_amp` 对几何合理性、高度误差、末端速度和执行器余量的影响。

输出目录：

```text
GJ/results/takeoff_high_aoa/adapter_sweep/
```

### `sweep_short_jump_takeoff.m`

针对“短距跃升”做两级筛选：先生成 `x=10/15/20 m`、`h=10 m`、`theta_initial=60/75/90 deg` 的 minimum-snap 候选并检查几何合理性，再选取较优候选接入 GJ 固定翼模型和控制器闭环验证。

输出目录：

```text
GJ/results/takeoff_high_aoa/short_jump_sweep/
```

当前结论：`x=10 m, h=10 m` 在现有边界条件下没有通过几何筛选；`x=15 m` 级候选可以闭环跃升到目标附近，但会触碰主油门和升降副翼限幅，属于激进候选，不是当前推荐基线。

使用说明和绘图模板见：

```text
GJ/tests/短距跃升筛选流程说明.md
```

- `test_steep_approach_openloop.m`：陡降/flare 候选轨迹的模型可行性筛选。
- `test_steep_approach_closedloop.m`：陡降/flare 闭环跟踪验证。

### `test_high_aoa_level_flight_throttle_pitch.m`

验证 GJ 固定翼控制器副本能否在大俯仰角参考下运行，并使用前后主桨油门差动辅助俯仰力矩。

输出目录：

```text
GJ/results/high_aoa_level_flight/
```

### `test_high_aoa_level_trim_search.m`

搜索固定翼大迎角平飞配平点。给定目标迎角和水平速度，使用前后主桨油门和左右同向舵面，使平动加速度和俯仰角加速度尽量接近 0。

输出目录：

```text
GJ/results/high_aoa_level_trim/
```

所有输出应保存到 `GJ/results/` 下对应子目录。
