# 感知缺口选型案例

## Multi-Convex MPC 为什么要找外部跟踪器

上游六障碍入口从独立的里程计话题读取自机、目标和各障碍的状态。原版能利用外部给定的障碍运动信息规划。迁移到未知场地时，需要确定哪个模块能处理机载观测，在线提供每个运动障碍的位置和速度。当时核查的是 Aerohub `dev` 提交 `92601692`。上游入口（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#预处理`） · 当时的 Aerohub 组件与接口清单（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#动态障碍状态来源调研`）

| 所需输入 | 当时找到的输出 | 选型判断 |
| --- | --- | --- |
| 被跟随人物的位置、速度 | Object Detection 提供 RGB-D 三维量测。已迁移的 Elastic 有任务内 KF 的接法 | 沿用 Object Detection 和任务内 KF，人物状态已有来源。 |
| 静态障碍信息 | `navigation_inputs` 提供固定坐标系点云，ROG-Map 提供占用和距离查询 | 已有静态几何来源，可按 Planner 的障碍表示进行适配。 |
| 多个运动障碍各自的位置和速度 | 点云和占用地图给出空间几何，已有目标跟踪接口面向单目标。MADER 演示的障碍轨迹由仿真脚本按已知运动生成 | 在所查入口中，缺少从机载观测识别多个障碍、跨帧关联并在线估速的生产者。外部选型集中在这一段。 |

最先试的是独立 ROS 2 包 `dynamic-obstacle-tracker`，它先分离动点，再跟踪各个点簇。后来对照 DYNUS 公开的独立跟踪节点，确认它可以从深度相机点云聚类、跨帧关联，输出带 ID 的预测轨迹，速度可从预测曲线的起点求得。这与缺失的数据处理相符，也允许保留 Multi-Convex MPC 求解器。两种实现的输入有差异，选型时仍需核对平台提供的点云和速度语义。候选包与 DYNUS 原节点的区别（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#dynus-掉轨机制对照`） · 公开入口与传感器输入复查（原工作区 `multi-convex-mpc-delivery/dev/multi-convex-mpc/README.md#dynus-回放的传感器输入复查`）

**迁移后的三柱复验。** 前视深度接入适配后的 DYNUS，LiDAR 提供静态占用。同段回放中，把三号柱补入空槽后连续三次选了侧绕，第四次柱子仍在槽里，正常路线的预测净空已达到门槛。随后两轮 AS2 速度入口仿真均连续通过三柱并在人物端停稳。复验步骤、逐轮数据及适用范围见[三柱复验记录](../../multi-convex-mpc/uav-adapt-planner/references/three-pillar-validation.md)。

## AirCap 如何判断地图能补到哪一步

上游 `mpc_DQMPC` 的静态避障分支用配置中的障碍位置计算斥力。目标任务若要求发现未知柱子，ROG-Map 的占用体素与碰撞查询可以提供在线几何。要沿用斥力入口，还需确定如何从观测得到它所需的障碍位置，并让滚动规划读取更新。若选择把地图接在输出端，能直接获得的是碰撞检查能力，生成绕行候选的能力要在 Planner 侧另行核实。上游斥力计算（原工作区 `aerohub-aircap-delivery/src/tool/navigation/planner/aircap/upstream/packages/flight/nmpc_planner/src/mpc_DQMPC.cpp`）
