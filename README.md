# GJ3：30-60 度初始支角下的 QP/KKT/闭环验证包

这个文件夹是从 `GJ` 中整理出来的独立实验包，用来保存当前“多初始支角跃升起飞”工作的源代码和结果。核心目的是比较三条链路：

1. 离线 constrained QP 规划路径。
2. fast endpoint KKT / realtime KKT preview 规划路径。
3. 飞机 closed-loop actual 实际闭环轨迹。

当前要回答的问题是：当起飞机从地面支起不同初始姿态角，尤其是 30-60 度时，原来的 constrained QP 语义是否仍然有效；降阶后的 fast KKT 是否还能贴近 QP；最终闭环飞机是否真的跟得上。

## 文件夹内容

- `planner/`
  轨迹规划相关代码，包括 constrained QP、endpoint fast KKT、轨迹多项式和约束工具。

- `model/`
  飞机动力学、气动力、地面接触力、六自由度仿真等模型代码。

- `fw_controller/`
  固定翼控制器、姿态控制、混控和执行器相关代码。

- `takeoff_experiment/`
  本次跃升起飞实验脚本，包括 QP 规划、fast KKT 实时重规划、闭环仿真、绘图和诊断脚本。

- `tests/`
  原工程中的测试脚本。`fw_setup_paths` 会把该目录加入 MATLAB 路径，因此这里也一并保留，保证 `GJ3` 可以独立运行而不产生缺失路径警告。

- `results/initial_support_angle_envelope/`
  原始多初始支角验证结果。

- `results/initial_support_angle_envelope_relaxed/`
  第一版放松语义结果。该版本把轨迹放得过松，末端出现明显前向超调。

- `results/initial_support_angle_envelope_relaxed_v2/`
  第二版结果。主要放松离线 constrained QP 语义，QP slack 有所降低，但 realtime KKT 和 closed loop 没有同步改善。

- `results/initial_support_angle_envelope_relaxed_v3/`
  第三版结果。把 realtime KKT shaping 也一起放松，KKT preview 仍然贴近 QP，但 closed loop 出现终端前冲和高度不足。

- `results/initial_support_angle_envelope_relaxed_v4/`
  第四版结果。采用中间强度的 realtime shaping，并提前 terminal refine/capture。35-40 度的 x 方向前冲有所降低，但终端高度和空速更差。这是当前复制进来的最新试验状态。

## 主运行脚本

在 MATLAB 中运行：

```matlab
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ3\takeoff_experiment\run_initial_support_angle_envelope.m')
```

该脚本会扫描初始支角，并依次评估：

- constrained QP 是否求解成功，以及语义约束是否通过；
- fast KKT preview 与 constrained QP 的误差；
- closed-loop actual 是否能跟踪成功。

绘图和诊断脚本：

```matlab
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ3\takeoff_experiment\plot_initial_support_angle_qp_paths.m')
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ3\takeoff_experiment\plot_initial_support_angle_kkt_closedloop_follow.m')
run('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ3\takeoff_experiment\diagnose_support_angle_tracking_after_1s.m')
```

当前绘图脚本默认读取：

```text
results/initial_support_angle_envelope_relaxed_v4
```

## 关键结果文件

最新版本 `relaxed_v4` 的主要结果：

- `results/initial_support_angle_envelope_relaxed_v4/initial_support_angle_envelope_summary.csv`
- `results/initial_support_angle_envelope_relaxed_v4/initial_support_angle_envelope_report.md`
- `results/initial_support_angle_envelope_relaxed_v4/initial_support_angle_kkt_closedloop_follow_summary.csv`
- `results/initial_support_angle_envelope_relaxed_v4/support_angle_tracking_after_1s_diagnostics.csv`

主要图像：

- `results/initial_support_angle_envelope_relaxed_v4/figures/initial_support_angle_qp_paths.png`
- `results/initial_support_angle_envelope_relaxed_v4/figures/initial_support_angle_qp_semantics.png`
- `results/initial_support_angle_envelope_relaxed_v4/figures/initial_support_angle_kkt_closedloop_paths.png`
- `results/initial_support_angle_envelope_relaxed_v4/figures/initial_support_angle_kkt_closedloop_height_time.png`

## 当前结论

目前的结果可以把问题分成两段来看：

第一段是 `constrained QP -> fast KKT preview`。这一段基本成立。对于 30-60 度初始支角，fast KKT preview 在多数测试版本中仍然能比较贴近 constrained QP 规划出来的路径。

第二段是 `command ref -> closed-loop actual`。这里才是主要瓶颈。仿真中 1 s 之后反复出现：

- elevon 打到 30 deg 限幅；
- pitch moment fraction 到 1；
- throttle 到 0.95；
- 末端空速不足；
- 末端 x 前冲，同时高度不足。

因此，当前问题不只是“QP 曲线是否好看”，也不只是“fast KKT 是否能求出来”。真正需要解决的是闭环可跟踪性：规划语义需要考虑飞机和控制器实际能否同时满足高度爬升、速度保持和末端到点要求。

后续改进方向应包括：

- 在 constrained QP 语义中加入 pitch moment、elevon、throttle 等闭环能力余量；
- 放松过于苛刻的后段高度进度约束；
- 重新考虑终端速度、终端时间和终端高度三者的组合；
- 必要时调整或重新设计末端跟踪控制器。
