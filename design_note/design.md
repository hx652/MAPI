# 原稿

整个基础设施服务于“方法实现+测试+实机部署”的完整流程

核心思想:
- 统一的任务描述
- 统一的结果
- python负责编排，cpp做为核心
- 方法实现时依赖具体后端的部分做成adapter, 提供统一的接口，比如碰撞检测相关的部分

整体架构:
```
数据集+索引
|
|
python加载数据
|
|
调用“方法”求解
|
|
python做结果分析和统计
```


方法实现时的考虑:
- 方法本身有自己的abstraction, 更贴近idea
- 在core algorithm的前后添加input adapter, output adapter。input adapter负责做“统一任务描述”与“core algorithm abstraction”之间的连接逻辑
- 方法在实现时就要考虑profiling, 方便做性能分析，找瓶颈

# 补充版

## 整体结构

```text
                        +-----------------------+
                        |   数据集 + 任务索引   |
                        +-----------+-----------+
                                    |
                                    v
                        +-----------------------+
                        |  Python Orchestrator  |
                        | 任务加载 / 实验编排 / 超时 |
                        +-----------+-----------+
                                    |
                         统一任务描述 + 方法配置
                                    |
                                    v
              +---------------------------------------------+
              |          C++ Planner Subprocess             |
              |                                             |
              |  input adapter -> core algorithm            |
              |                -> output adapter             |
              |                -> profiling                 |
              +----------------------+----------------------+
                                     |
                              统一结果 + 日志
                                     |
                                     v
              +---------------------------------------------+
              |          Validator / Recorder               |
              | 碰撞、约束、终点检查 / 结果与轨迹保存       |
              +----------------------+----------------------+
                                     |
                    +----------------+----------------+
                    |                                 |
                    v                                 v
          +-------------------+             +-------------------+
          | Statistics/Report |             | Simulation / Real |
          | 成功率、耗时、路径质量 |             | 闭环仿真与实机执行  |
          +-------------------+             +-------------------+
```

## 任务与数据集

统一任务描述包含：
- 机械臂模型与底座配置
- 环境与障碍物
- 初始状态与最终目标
- 路径、同步、速度等可选约束
- 任务ID、版本和随机种子

数据集同时覆盖成功、无解、超时、窄通道及高耦合案例，并按机械臂数量、拥挤程度和耦合程度进行标记。

## 方法调用

C++方法封装为独立可执行程序，Python通过子进程以“一次完整规划任务”为粒度调用。

支持两种模式：
- 每个任务启动独立进程，用于正式benchmark和故障隔离
- 持久化worker进程，用于开发调试和降低初始化开销

输入和输出使用带版本的统一协议。`stdout`仅输出机器可读结果，`stderr`记录日志；Python统一处理超时、崩溃和资源限制。子进程协议只存在于外层wrapper，core algorithm不依赖它。

## 统一结果

结果包含：
- 成功、无解、超时、崩溃等状态
- 路径或时间参数化轨迹
- 规划时间、路径质量及分阶段profiling
- 实际使用的方法参数和版本

使用独立Validator检查轨迹的连续性、碰撞、约束和终点，不由规划方法自行判定结果是否正确。

## 测试层次

- 单元测试：adapter、碰撞检测和轨迹验证
- 离线benchmark：多次重复并统计成功率、时间和路径质量
- 闭环仿真：加入控制、延迟、扰动及动态障碍
- 实机测试：复用同一任务和结果接口，增加跟踪误差和安全事件记录

## 后端适配范围

这里的“后端”不是单一维度。一个完整运行配置通常由机器人模型、运动学、碰撞检测、初始规划、轨迹处理、仿真或实机执行等多个后端组合而成。综合框架可能同时覆盖多个维度，但不应因此让 core algorithm 直接依赖整个框架。

计划在基础设施中明确以下 adapter 边界：

- `RobotModelBackend`：加载模型并提供关节、link、planning group 和状态布局
- `KinematicsBackend`：FK、IK、Jacobian，以及需要时的动力学计算
- `CollisionBackend`：离散/连续碰撞检测、距离查询和 allowed collision 语义
- `InitialPlannerBackend`：从起始状态和目标生成每台机械臂的初始路径
- `TrajectoryProcessorBackend`：重采样、时间参数化和速度/加速度/jerk 约束处理
- `SimulatorBackend`：闭环动力学、传感器、延迟和扰动仿真
- `ExecutionBackend`：向仿真控制器或真实机械臂发送轨迹并采集执行状态

这些接口的具体形态应由首批方法的实际需要驱动，不要求一开始同时实现所有 adapter。

### 综合运动规划框架候选

- **MoveIt 2**：提供 RobotModel、PlanningScene、碰撞检测、运动学插件、规划器插件、轨迹处理和执行接口
- **Tesseract Robotics**：偏工业运动规划，提供环境模型、运动学、离散/连续碰撞检测、轨迹优化和插件接口
- **Drake**：提供多体模型、几何查询、数学优化、运动规划和动力学仿真
- **OMPL**：采样式规划算法库，需要由外部提供状态空间、状态有效性和碰撞检测
- **cuRobo**：基于 CUDA 的 IK、碰撞检测、几何规划和轨迹优化，可作为 GPU 后端或性能基线

这几项并不互斥。例如可以使用 MoveIt 管理模型和场景，同时使用 OMPL 或自研方法完成规划。

### 物理与闭环仿真候选

- **PyBullet / Bullet**：轻量，Python 使用方便，同时具有 C++ 核心，可用于快速闭环测试和碰撞查询
- **MuJoCo**：适合关节系统和接触动力学，提供 C/C++ API 与 Python bindings
- **Gazebo Sim**：适合 ROS 2、传感器、ros2_control 和系统级闭环测试
- **NVIDIA Isaac Sim**：GPU 加速、高保真场景、OpenUSD、ROS 2 以及 SIL/HIL 工作流
- **CoppeliaSim**：集成度较高，支持 Python/C++、ZeroMQ 和 ROS 2 接口
- **Webots**：相对轻量的完整机器人仿真器，具有 ROS 2 和多机器人支持
- **Drake Simulator**：可与 Drake 的模型、几何和优化组件共用同一表示
- **Mock/Kinematic Backend**：不进行动力学仿真，仅按时间推进状态；用于协议、单元测试和确定性 benchmark

### 机器人模型、运动学与动力学候选

- **MoveIt Core / RobotModel**
- **Pinocchio**：高性能刚体运动学、动力学及其导数，提供 C++ 与 Python 接口
- **Drake MultibodyPlant**
- **Orocos KDL**
- **TRAC-IK**
- **IKFast**
- **MuJoCo Model API**

KDL、TRAC-IK 和 IKFast 主要作为 IK 实现候选；Pinocchio、Drake 和 MuJoCo 还可提供动力学相关能力。

### 碰撞与距离查询候选

- **FCL / hpp-fcl**
- **Bullet Collision**
- **MoveIt CollisionEnv / PlanningScene**
- **Tesseract Collision**：统一接口下可使用 Bullet、FCL 等实现，并支持离散与连续碰撞检测
- **Drake SceneGraph**
- **cuRobo Collision**
- **仿真器原生碰撞查询**：PyBullet、MuJoCo、Isaac Sim 等提供的查询接口

Validator 与规划方法可以使用相同或不同的碰撞后端。使用不同后端有助于发现实现问题，但必须统一几何模型、碰撞过滤和容差语义。

### 轨迹处理候选

- **MoveIt trajectory processing**
- **Ruckig**：在线轨迹生成以及速度、加速度、jerk 限制处理
- **TOPP-RA**：对给定几何路径进行受约束的时间参数化

### 仿真与实机执行候选

- **ROS 2**：进程通信、状态发布和动作接口
- **ros2_control**：统一仿真与真实硬件的 command/state interface
- **JointTrajectoryController**：接收时间参数化关节轨迹并提供执行监控
- **机械臂厂商驱动**：Franka、Universal Robots、KUKA、ABB 等，通过独立 execution adapter 接入

### 实机部署方案

当前实机部署中最常用的方案是 **厂商驱动 + ros_control**：厂商驱动负责与机械臂控制器通信并提供硬件接口，ros_control 负责统一控制器管理、状态读取和轨迹指令下发。规划基础设施通过 execution adapter 对接该控制层，从而隔离不同厂商接口的差异。

### 模型与场景格式

不同后端原生使用的格式不同，adapter 需要明确支持范围和转换损失：

- **URDF/Xacro**：机器人结构、关节、几何和惯量
- **SRDF**：planning group、默认状态、end effector 和 allowed collision 等语义信息
- **SDF**：Gazebo/Drake 等使用的场景和模型格式
- **MJCF**：MuJoCo 原生模型与场景格式
- **USD/OpenUSD**：Isaac Sim 的场景和资产表示

统一任务描述不应直接等同于其中任意一种外部格式。数据集可以保存源模型及其版本，具体后端 adapter 负责加载或转换。

### 当前阶段的选择

首要目标是完成基础框架，并离线测试已有 Stop-N-Go 方法，因此当前范围为：

- 暂时不实现 Gazebo、PyBullet、MuJoCo、Isaac Sim 等仿真器 adapter
- 首个方法后端固定使用 **MoveIt 2** 的 RobotModel、PlanningScene 和碰撞检测能力
- 这里的“Stop-N-Go 方法”指以 Stop-N-Go 为核心、从原始多臂规划问题生成最终多臂轨迹的完整方法，而不只是接收既有轨迹的核心协调算法
- 数据集和 MAPI 的 planner 输入不预先提供每台机械臂的初始路径/轨迹；初始规划由完整方法内部完成
- 在方法内部保留 `InitialPlannerBackend` 边界，后续决定使用 MoveIt、OMPL 或其他方法从起终点生成初始路径/轨迹，并通过分阶段 profiling 将其与 Stop-N-Go 核心搜索区分开
- 使用离线 Validator 检查轨迹连续性、碰撞、约束和终点，不要求启动控制器或物理仿真器
- 仿真适配放在离线方法实现、测试和统计链路稳定之后

# 实现相关内容

## high-level的讨论

### 数据集格式以及每条数据要包含的信息

目前考虑的是: 多机械臂运动规划，机械臂是同构的

每条数据必须包含:
- 每个机械臂的基座配置
- 每个机械臂的起始状态
- 每个机械臂的目标状态(有end effector pose和joint goal两种类型)
- 障碍物的信息(暂时不考虑)

每个数据集整体要保存一份:
- 单机械臂的urdf(模型描述)
- 机械臂的srdf(要根据参数由程序生成还是用固定的)
- 可能涉及到的物体的模型(障碍物，暂时不考虑)


### 期望实现的过程是什么样的

### 代码架构

### 必须实现的abstraction

# 方法实现中的 Adapter

方法实现中，凡是依赖具体框架或库的能力，都应尽量通过 adapter 访问。adapter 对 core algorithm 暴露稳定、贴近算法需求的统一 interface，并在内部完成后端数据类型、调用方式和语义的转换。例如，算法只调用统一的 `checkCollision(state)`，而不直接操作 MoveIt、FCL 等后端对象。

这样做的意义是：core algorithm 不与某个后端绑定，便于替换实现、使用 mock 做单元测试，并保证离线测试、仿真和实机部署复用同一套算法逻辑。统一的不仅是函数签名，还应包括坐标系、关节顺序、单位、容差、碰撞过滤和错误语义。

实现新方法时，应检查是否涉及以下 adapter：

- **输入/输出适配**：统一任务描述与方法内部表示之间的转换；方法结果到统一结果协议的转换
- **机器人模型适配**：关节、link、planning group、状态布局和模型加载
- **运动学/动力学适配**：FK、IK、Jacobian，以及方法需要时的动力学计算
- **碰撞与距离查询适配**：自碰撞、机械臂间碰撞、环境碰撞、连续碰撞和最小距离
- **约束与状态有效性适配**：关节限制、速度/加速度限制及方法特有约束
- **初始规划适配**：为每台机械臂生成或读取初始路径
- **轨迹处理适配**：插值、重采样、平滑和时间参数化
- **执行适配**：向仿真器或真实机械臂发送轨迹，并读取状态与执行结果

不要求每个方法实现全部 adapter；只实现其实际依赖的部分，但应避免把对应后端的类型和逻辑泄漏到 core algorithm 中。
