# 来源与仓库边界

## 1. 来源

独立规划器的数值核心整理自本机仓库：

```text
D:\D_zx\26WORK\ShengTai\0610ST_mini_controller\GJ
```

对应的签名提交为：

- `f80ba0a feat(planner): restore three-stage qp kkt authority`
- `57af14b feat(takeoff): track three-stage kkt authority`

迁移时只复制了以下规划数值职责：

- minimum-snap QP 组装；
- constrained QP 求解；
- 活跃约束模板提取；
- 缩放 KKT 求解；
- 三阶段高度计划；
- 多项式轨迹求值。

## 2. 未迁移内容

- 飞机质量、惯量、气动或推进参数；
- 地面接触和弹性支架；
- 电机、螺旋桨与传输延迟；
- 固定翼控制器、控制分配和闭环模式；
- Simulink 模型、离架日志和原始结果 MAT；
- `D:\Program\ST` 中的任何文件。

默认初始 p/v/a/j 是从已接受规划边界中冻结下来的普通数值。它们用于复现规划问题，但不会加载来源模型。

## 3. API 边界

`src/private/gj_*` 保留历史函数名，便于核对来源和数值回归。它们是 MATLAB private 实现，不是稳定公共接口。新代码应调用 `src/tp_*`，从而允许将来替换内部求解器而不改变用户操作方式。
