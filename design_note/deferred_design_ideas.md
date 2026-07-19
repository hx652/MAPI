# Deferred Design Ideas

本文件用于收集值得保留、但当前阶段暂不实现的设计想法。每项想法应记录提出日期、核心内容和暂缓原因。

## Planner 能力注册

提出日期：2026-07-17

### 设想

未来可以在 MAPI 中注册 planner，由 planner 声明其支持的问题类型、所需后端能力和协议版本。MAPI 根据 planner 声明、具体问题和运行配置，判断需要生成哪些输入制品，并在启动 planner 前检查能力是否匹配。

能力应表达为可组合的集合，而不是单一的等级。例如：机器人模型、FK、IK、离散或连续碰撞检测、初始规划、时间参数化等。planner 声明需要的能力，具体 backend adapter 决定这些能力对应 URDF、SRDF、YAML 或其他文件。planner 的静态能力声明也应与随机种子、超时、算法参数等单次运行配置分开。

可能涉及的抽象包括：

- `PlannerDescriptor`：声明 planner 身份、协议版本、支持范围和所需能力。
- `CapabilityResolver`：结合 planner、问题和运行配置，确定本次所需制品。
- `ArtifactExporter`：生成具体后端制品。

### 当前决定

当前阶段先采用固定的 planner 输入文件格式，不实现注册、能力解析和按需制品生成，以降低首个 Stop-N-Go 完整方法的接入难度。固定协议稳定并积累更多 planner 的实际需求后，再根据本设想演进，避免过早抽象。
