# MAPI: Multi-Arm Planning Infrastructure

MAPI 是面向多机械臂运动规划的基础设施，旨在打通算法方法实现、标准化测试与仿真/实机部署的完整流程。项目以统一的任务描述和结果协议连接各个环节，使用 Python 负责任务加载、实验编排与统计分析，使用 C++ 实现核心规划算法及高性能组件。

通过可替换的后端适配器、独立的结果验证和内置性能分析，研究者可以专注于算法本身，并在离线数据集、闭环仿真和真实机器人之间复用同一套方法与接口。

## 当前实现范围

当前代码完成了 `plans.md` 中 7.15 阶段的数据入口：

- 从 SQLite 索引筛选任务，并按需加载任务 JSON，不扫描完整任务目录。
- 支持按机械臂数量、任务 ID、总样本数或分组样本数进行确定性抽样。
- 将新格式或旧版并行数组格式转换为经过校验的 `MultiArmPlanningProblem`。
- 按 `design_note/7.17.md` 生成完整的 planner workspace，包括名称隔离的
  多臂 URDF/SRDF、状态映射、planner 配置和 MoveIt 规划配置。
- 支持通过单任务入口依次加载任务、导出 workspace、调用 Stop-N-Go，并完整
  保存 planner 的原始 stdout、stderr 和进程记录。

尚未实现批量实验编排、轨迹验证、结果统计和实机部署。

## 数据集约定

```text
dataset/
├── dataset.yaml
├── index.sqlite
├── robot/
│   ├── robot.urdf
│   ├── semantic.yaml
│   └── meshes/
└── tasks/
    └── <task_id>.json
```

`dataset.yaml` 声明格式版本、世界坐标系、索引和单臂模型：

```yaml
schema_version: "1.0"
index_schema_version: "1.0"
world_frame: world
units:
  length: meter
  angle: radian
index: index.sqlite
robot:
  model_version: ur5-v1
  resource_digest: sha256:<机器人资源闭包摘要>
  urdf: robot/robot.urdf
  semantic: robot/semantic.yaml
```

索引中的每条任务必须记录文件大小、修改时间、格式版本和内容 SHA-256。`semantic.yaml` 至少包含 `joint_names`、`base_link` 和 `tip_link`，其中 `joint_names` 必须严格对应 base 到 tip 的活动关节顺序。任务使用 `arms` 数组组织同构机械臂；每个 pose 必须明确写出 `frame_id`，每个 goal 必须且只能选择 `joint` 或 `end_effector_pose` 类型。当前 MoveIt 导出固定使用米和弧度，并仅接受以数据集 `world_frame` 为参考的基座和末端位姿。

MoveIt exporter 还需要一个单臂参考配置目录，其中包含 `planner.json`、
`joint_limits.yaml`、`kinematics.yaml` 和 `ompl_planning.yaml`。当前 UR5 数据集
对应的参考模板位于 `reference_configs/ur5/`。导出时会根据机械臂数量展开关节
名称与 planning group；参考配置在 exporter 构造时读取并形成快照。

## 使用

```bash
python3 -m pip install -e .
mapi-select --dataset-path /path/to/dataset --arm-counts 2 3 \
  --samples-per-arm-count 2=100,3=50 --shuffle --seed 7
```

运行一个任务：

```bash
mapi-run --dataset-path /path/to/dataset \
  --task-id 000004 \
  --workspace-root /path/to/workspaces \
  --moveit-config-dir reference_configs/ur5
```

`mapi-run` 与 `mapi-select` 共用任务选择参数，也可以直接运行一组确定性选择的任务：

```bash
mapi-run --dataset-path /path/to/dataset \
  --arm-counts 2 3 --samples-per-arm-count 2=10,3=10 \
  --shuffle --seed 7 \
  --workspace-root /path/to/workspaces \
  --moveit-config-dir reference_configs/ur5
```

也可以通过 `--config` 读取 `dataset_path` 和 `query`，再由命令行覆盖具体选择项。
每个任务的 workspace 和进程记录独立保存；所有任务都会依次运行。

运行测试：

```bash
python3 -m unittest discover -v
```
