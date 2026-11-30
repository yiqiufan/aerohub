# Multi-Convex MPC 迁移技能候选

本页汇总 Multi-Convex MPC 的候选正文与专项参考。节点边界候选以本目录的 `hashes.txt` 所列版本为准，独立节点边界草稿同时作为补丁基线保存在上一级。 证据后附原工作区路径时，该文件随原项目留存。

三柱场景在正式 AS2 FollowTimedPath 入口完成两轮 3/3 通行，并在人物端停稳。雷达同输入回放、深度清图条件与动障后方候选的取舍收录在[三柱案例](uav-adapt-planner/references/three-pillar-validation.md)。

按 `eva-tracker` 的目录样式整理。每个子目录包含完整 `SKILL.md` 和配套文件，跨技能和仓库级链接按原仓库目录结构解析。本轮新增的段落与参考材料均可从下表进入。[迁移与卡点](https://github.com/Air-Suck/aerohub/blob/ec4f24fbcb9b705f2b8588fc7376ac6f0b25073d/README.md) · [原件 SHA-256](cur-skill-integrity.json) · [补丁](cur-skill.patch) · [原件和候选哈希](hashes.txt)

**三根动柱闭环已在 AS2 速度入口通过两轮。** 飞机连续越过三根动柱，在人物端停稳，两轮停稳时距人物分别为 1.60 m、2.02 m。复验时先核对每根柱的位置和速度是否进入 MPC，再看它如何选路，最后检查飞机实际飞到哪里。[三柱复验步骤与卡点](uav-adapt-planner/references/three-pillar-validation.md) · 两轮验收数据（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/dynus-mpc-sitl/continuous-through/spare-slot-flights/closed-loop-summary.json`）

| 候选 | 回写的方法 | 本轮证据 |
| --- | --- | --- |
| [架构分析](uav-analyze-repro-architecture/SKILL.md) | 参照已迁移项目直接消费检测，在各 Tracker 内管理任务状态。核对检测类别、世界系速度和动态障碍状态来源。 | 远端 Elastic 与其他项目的接口对照（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#直接检测接入对照`） |
| [ROS 适配](uav-adapt-ros/SKILL.md) | 用非恒等姿态核查子系速度变换，核查同步时差、求解后帧龄与断流期间原版和新节点的输出。 | Noetic 对照及 Humble 回放（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md`） |
| [Planner 适配](uav-adapt-planner/SKILL.md) | 核对预测 yaw、QP 残差、视线与机体净空。依据实际生效参考计算未来锚点，校验连续插值与制动，分别核验 AS2 终态和实际停稳。 | [未来交接与断流](uav-adapt-planner/references/receding-velocity-output.md#未来交接与检测断流) · 远端 SITL（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#远端-airsim--px4-sitl`） |
| [节点边界](ros2-design-node-boundaries/SKILL.md#交付) | 将优化快照和热启动放在 Planner，感知进程持有跨帧身份。依据实际执行反馈决定滚动接续。 | [节点与执行边界](https://github.com/Air-Suck/aerohub/blob/ec4f24fbcb9b705f2b8588fc7376ac6f0b25073d/README.md) |

证据覆盖六障碍主入口、回放和远端 AS2 实际执行。仿真目标来自场景 RGB-D 和 GPU 检测。实时 LiDAR 模式使用场景物体的实际传感回波。[点云输入与执行复核](uav-adapt-planner/references/receding-velocity-output.md#有限障碍槽与点云执行复核) · 点云长测（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#实时-lidar-跟随`）

核查动态障碍漏检是否与距离有关时，保持地图和跟踪参数一致，只移动固定探针。分开记录独立回波、分割动点、匹配轨迹、ID 连续性和折返方向，并用真值速度对照两轮的实际运动节奏。真值留在评分侧。对比上游的漏测处理时，分别核对跟踪状态超时、漏测时的轨迹发布、规划器对旧预测的保留，以及真机启动中节点是否启用。1 号柱近距离对照（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#1-号柱近距离对照`） · DYNUS 掉轨机制对照（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#dynus-掉轨机制对照`）

位置准确但速度偏低时，先用已知速度与不同采样率分离滤波时标和输出轨迹的时间单位。核对输出多项式的实际消费者如何求导，再用同录包分步验证发布速度和关联。验收折返时同时记录实际观测到的簇大小、最近关联距离、旧轨更新时间、换向延迟与 ID，并用可分离的双障碍对照检查串号。每个实采视角只对有独立可见性证据的轨迹评分。排查近地或背景大簇时，用三维目标邻域追溯同一连通簇，二维平面邻域可能把与目标分离的地面簇选进来。速度与关联实录对照（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#dynus-预测起点速度和折返关联修正`）
