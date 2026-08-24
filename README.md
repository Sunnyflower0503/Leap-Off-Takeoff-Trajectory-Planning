# 独立跃升起飞轨迹规划器

这是一个不包含飞机、地面、支架、电机、螺旋桨或控制器模型的 MATLAB 轨迹规划仓库。当前实现以三阶段高度语义生成全量 constrained QP 轨迹，并可从通过审计的 QP 解中提取活跃约束，构造 fast KKT 轨迹。40 m 和 50 m 两个冻结工况已在 MATLAB R2025b 中通过回归。

## 当前结构

```text
trajectory_planner/
├── src/                 # 稳定的 tp_* 公共接口
│   └── private/         # QP/KKT 数值核心，不作为公共 API
├── examples/            # 40/50 m 一键示例和自定义任务示例
├── tests/               # 模型隔离、QP、KKT和端点回归
├── docs/                # 架构、配置和验证证据
├── outputs/             # 本地生成结果，默认被 Git 忽略
└── startup.m            # 添加 src/ 和 examples/ 到 MATLAB 路径
```

仓库中没有 `.slx`、`.mdl`、飞行动力学参数或执行器模型。默认初始状态是一组冻结的数值边界，用于复现已经验证的离架规划条件；用户可直接替换这些数值。

## 环境要求

- MATLAB；当前验证环境为 R2025b。
- Optimization Toolbox，因为全量 QP 调用 `quadprog`。
- 只运行 fast KKT 仍建议先运行一次全量 QP，用它冻结对应任务的活跃约束模板。

## 一键运行

在 MATLAB 中：

```matlab
cd('D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\trajectory_planner')
startup

% 只计算并返回结果，不写文件
result = run_planner_example("50m", false);

% 计算并在 outputs/ 下生成 CSV、MAT 和 PNG
result = run_planner_example("50m", true);
```

将 `"50m"` 改成 `"40m"` 即可运行 40 m 任务。

## 直接调用规划接口

```matlab
startup

request = tp_default_request("50m");
config = tp_default_config();

% Phase 1：全量 constrained QP
qp = tp_plan_qp(request, config);
assert(qp.metrics.pass, qp.metrics.fail_reason);

% Phase 2：提取活跃约束并求解 fast KKT
template = tp_extract_kkt_template(qp, config);
kkt = tp_plan_kkt(qp, template, config);
assert(kkt.metrics.pass);

% 任意时刻查询 p/v/a/j/snap
sample = tp_eval(kkt, [0, 1, 2, request.duration_s]);

% 显示轨迹
tp_plot_plan(kkt);
```

数据流为：

```text
初始/终端 p-v-a-j + 时长 + 三阶段约束
                    |
                    v
            full constrained QP
                    |
          轨迹 + 约束余量/乘子
                    v
          活跃约束模板提取
                    |
                    v
              fast KKT 轨迹
                    |
                    v
             p/v/a/j/snap 输出
```

## 修改任务

位置使用 NED 坐标：`x` 向前、`y` 向右、`z` 向下，因此 10 m 高度写成 `z=-10`。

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
```

完整字段、单位和三阶段参数见 [配置说明](docs/CONFIGURATION.md)。自定义任务不自动继承 40/50 m 的 PASS 结论，必须检查 `qp.metrics.pass`、约束余量和轨迹图。

## 输出文件

`run_planner_example(..., true)` 会创建带时间戳的目录，其中包括：

- `trajectory.csv`：时间、位置、速度、加速度、jerk 和 snap；
- `metrics.csv`：QP 或 KKT 验收指标；
- `constraint_audit.csv`：QP 约束余量、乘子和活跃标记；
- `plan.mat`：完整 MATLAB 规划结果；
- `trajectory.png`：轨迹及一到三阶导数图。

默认不会覆盖已有输出目录，`outputs/` 内容也不会进入 Git。

## 验证

从仓库根目录运行：

```matlab
startup
cd tests
run_all_tests
```

该命令已实际运行并通过 40 m、50 m 的 QP/KKT、三阶段形态、端点和“仓库不含模型”检查。具体数值见 [验证报告](docs/VALIDATION.md)。

## 边界

- 本仓库只证明轨迹优化和 QP→KKT 降阶，不证明飞机能够跟踪该轨迹。
- 不包含执行器延迟、地面接触、支架变形、控制器、风或传感器噪声。
- 当前 fast KKT 验证是由同任务全量 QP 提取的一次性活跃集；对大幅改变的任务，应重新运行 QP 和活跃集提取。
- `D:\Program\ST` 和原 `GJ` 仓库不是运行依赖，也不会被本仓库写入。

## 延伸阅读

1. [架构与边界](docs/ARCHITECTURE.md)
2. [配置与自定义任务](docs/CONFIGURATION.md)
3. [验证报告](docs/VALIDATION.md)
4. [来源记录](docs/PROVENANCE.md)
