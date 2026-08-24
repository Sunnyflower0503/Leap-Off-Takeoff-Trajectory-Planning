# 配置与自定义任务

## 1. 请求字段

| 字段 | 形状 | 单位 | 说明 |
|---|---:|---:|---|
| `request.name` | 标量字符串 | — | 任务标识和模板匹配标识 |
| `initial.p_ned_m` | 1×3 | m | 初始位置 `[x,y,z]` |
| `initial.v_ned_mps` | 1×3 | m/s | 初始速度 |
| `initial.a_ned_mps2` | 1×3 | m/s² | 初始加速度 |
| `initial.j_ned_mps3` | 1×3 | m/s³ | 初始 jerk |
| `target.p_ned_m` | 1×3 | m | 终端位置 |
| `target.v_ned_mps` | 1×3 | m/s | 终端速度 |
| `target.a_ned_mps2` | 1×3 | m/s² | 终端加速度 |
| `target.j_ned_mps3` | 1×3 | m/s³ | 终端 jerk；默认不作为硬终端等式 |
| `duration_s` | 标量 | s | 规划时长 |

所有向量均使用 NED。高度 12 m 对应终端 `z=-12 m`。

## 2. 默认冻结任务

两个默认任务使用相同初始数值边界：

```matlab
p0 = [0.138382578852847, 0, -0.269992190678304];
v0 = [1.76498761313331, 0, -0.0131483858861008];
a0 = [11.3431279546185, 0, -0.726549248191972];
j0 = [0, 0, 0];
```

这只是规划器输入数据，不是动力学模型。默认 40 m 和 50 m 终端条件分别为：

| 工况 | 终端位置 / m | 终端速度 / m/s | 终端加速度 / m/s² | 时长 / s |
|---|---|---|---|---:|
| 40 m | `[40,0,-10]` | `[9,0,0]` | `[1,0,0]` | 5.5 |
| 50 m | `[50,0,-10]` | `[9,0,0]` | `[0.5,0,0]` | 5.5 |

## 3. 关键配置

| 字段 | 默认值 | 作用 |
|---|---:|---|
| `solver.poly_order` | 9 | 单段多项式阶数 |
| `solver.qp_algorithm` | `interior-point-convex` | `quadprog` 算法 |
| `constraints.n_check` | 120 | QP 采样约束密度 |
| `constraints.gamma_max_deg` | 65 | 线性化最大航迹角 |
| `constraints.vx_min_late` | 8 m/s | 后段最小前向速度 |
| `constraints.phase_height_tau` | `[0,.42,.64,1]` | 阶段时间节点 |
| `constraints.phase_height_ratio` | `[0,.66,.69,1]` | 阶段高度进度 |
| `constraints.phase_height_corridor_m` | 1.24 m | 高度走廊半宽 |
| `constraints.slack_pass_tol` | `1e-3` | QP 最大松弛验收门槛 |
| `audit.n_eval` | 1001 | 密集网格审计点数 |
| `kkt.position_max_error_m` | 0.01 m | QP–KKT 最大位置差门槛 |

## 4. 推荐修改顺序

1. 先修改 `request` 的目标位置、速度、加速度和时长。
2. 运行 `tp_plan_qp` 并检查 `metrics.pass` 与 `fail_reason`。
3. 查看 `tp_plot_plan(qp)` 和 `qp.constraints`，不要只看终点。
4. 只有 QP 通过后，才提取新的 KKT 模板。
5. 检查 KKT 的位置、速度、加速度和约束误差，再保存结果。

不要把旧任务的 KKT 模板直接用于明显不同的新任务。模板中的活跃行是从特定 QP 乘子中提取的，并不是通用规则。

## 5. 自定义示例

```matlab
request = tp_default_request("50m");
request.name = "custom_45m_12m";
request.target.p_ned_m = [45, 0, -12];
request.target.v_ned_mps = [9, 0, 0];
request.target.a_ned_mps2 = [0.7, 0, 0];
request.duration_s = 6.0;

config = tp_default_config();
config.constraints.phase_height_corridor_m = 1.5;

qp = tp_plan_qp(request, config);
if ~qp.metrics.pass
    disp(qp.metrics.fail_reason)
    return
end

template = tp_extract_kkt_template(qp, config);
kkt = tp_plan_kkt(qp, template, config);
```

示例文件为 `examples/custom_request_example.m`。该自定义数值只是接口演示，没有冻结验收结论。
