# AirHunt 主动语义搜索 Tool

上游：https://github.com/Robotics-STAR-Lab/AirHunt（RA-L 2026，无人机室外主动语义搜索：
结合目标描述与飞行代价决定下一步观察点）。子模块锁定提交：
`d520a25907976f78aeba61eaf31445253fd030d8`（main tip，2026-11-27 锁定，Release 提交）。

> ⚠️ **许可证记录（如实）**：上游仓库根目录**不存在任何 LICENSE / COPYING 文件**
> （README 徽章亦未声明许可证）。`third_party/` 内的 `LICENSE`（11 556 B，Apache-2.0 形态）
> 属 vendored 组件自带，不覆盖上游本体代码。本仓库仅以 git 子模块（gitlink）引用、
> 不复制源码入库；若后续适配层需逐字复制上游 prompt/算法逻辑，对外分发前必须先向上游
> 确认许可证意图。已记入迁移卡点 C1。

> ⚠️ **本期范围（2026-11-27，2026-11-28 增量）**：本目录包含 `upstream/` 子模块、
> 本 README、`docker-baseline/` 离线基线工具与 `ros2_adapter/airhunt_exec_adapter/`
> （执行链适配：`as2_exec_proxy` + `pos_cmd_relay` + launch）。执行链已在 4090
> 服务器双飞绿（2026-11-28，M2 证据 m2-flight2-55739bcb）；仓库化部署形态见
> `deployment/airsim/demos/airhunt_cabinlake/`。**ROS1→Humble 算法迁移仍未开始**
> （卡点 K2），当前验收形态为 ROS1 基线对照；能力卡片未创建。
> 过程记录在 `skill/temp/airhunt-20261127/`，静态检查证据在
> `log/airhunt-static-20261127/`，任务归档在 `dev/airhunt-20261127/`。
> 过程记录在 `skill/temp/airhunt-20261127/`，静态检查证据在
> `log/airhunt-static-20261127/`，任务归档在 `dev/airhunt-20261127/`。

## 1. 上游真实管线（源码追踪，非论文宣称）

启动链：`scripts/run-example.sh` → `examples/cabinlake_umbrella/run.py`（前置检查：
ROS master 11311 / AirSim 41451 端口独占、`AIRHUNT_ENV_EXECUTABLE`、
`sam2.1_hiera_large.pt` + `groundingdino_swint_ogc.pth` 权重、`DASHSCOPE_API_KEY`）
→ `configs/navigation.launch` → `airhunt_bridge/scripts/sensor_bridge.py`
（节点 airsim_ros_bridge）+ `exploration_manager/launch/airsim_exploration.launch`
（init_x=-1.04, init_y=11.68, init_z=2.0）。

感知侧（**不在 ROS 内**，Python 进程）：

| 能力 | 输入 | 输出 | 位置 |
| --- | --- | --- | --- |
| 全景分割+开放词汇检测 | AirSim RGB/depth（msgpack-rpc 直连） | 实例掩码+2D box | `perception/airhunt/server.py`（build_sam2 / load_model） |
| 3D 价值图/场景图 | 深度反投影+掩码 | 对象级 3D 记忆 | `perception/airhunt/scene.py`（41 KB，源自 3D-Mem/ConceptGraphs 系） |
| 语义推理 | 图像+目标描述 | 观察/确认判断 | `perception/airhunt/reasoning.py` → `qwen.py`（Qwen3-VL，DashScope 云端 API） |
| 规划侧桥接 | ROS Path/PoseStamped | 价值图查询/视点写入 | `perception/airhunt/bridge.py`（rospy 节点，message_filters 同步） |

规划侧（ROS Noetic catkin 工作区，RoboStack 形态装在 Ubuntu 24.04）：

| 能力 | 输入 | 输出 | 位置 |
| --- | --- | --- | --- |
| 传感器桥 | 伪 odom | 3 相机 RGB+depth 7 路 | `airhunt_bridge/scripts/sensor_bridge.py`（depth_scale 1.00117325） |
| 探索规划 | 建图/frontier | PositionCommand 序列 | `exploration_manager`（FUEL 系）+ `bspline*`/`path_searching`/`poly_traj` |
| 观察点次序 | 候选视点 | 访问次序（rho=0.15） | `third_party/sop_solver`（FALCON 内 SOP，**含上游本地改动**，见 UPSTREAM.txt） |
| 伪控制器 | /planning/pos_cmd | ~odom（伪） | `pose_controller/src/pose_controller.cpp` |

## 2. 执行链事实：上游不经过任何飞控（迁移最大卡点）

```
exploration_manager ──/planning/pos_cmd──▶ pose_controller
    ▲                                          │ (把指令当状态：加速度→姿态四元数，
    │                                           │  100 Hz 发布伪 odom，pose_controller.cpp L15-64)
    │                                           ▼
    │                              sensor_bridge.setodom_cb
    │                        (x/y 互换、z 取负、quat 绕 Z 旋 π/2，L31-46)
    │                                           │
    │                                           ▼
    └── 建图/规划 ◀── simGetImages ◀── 主线程 setVehiclePose 写 AirSim（运动学直驱）
```

- `pose_controller.cpp` 订阅 `position_cmd` 后**把指令位置/速度直接写进 odom**（无积分、无动力学、
  无飞控），并以 100 Hz timer 发布；`sensor_bridge.py` 把该伪 odom 变换后写回 AirSim 位姿并渲染。
- 结论：这是**运动学闭环仿真**（指令即状态），与 CityNav 的 teleport 同类问题、但形态为
  "连续伪 odom 反馈"：规划器期望消费与自己指令同源的 odom。接入 AS2/PX4 后反馈源变为
  真实状态估计，规划-执行一致性必须重新论证（滚动规划参考 p/v/a/yaw 来源、迟到拒绝语义）。
- 迁移铁律：真实执行必须走 AS2 Behavior + PX4 SITL；上游 ROS 侧保留为算法源码，
  伪 odom 链不得进入活动部署（仅离线基线可用）。

## 3. AeroHub 能力映射（接入设计，未实现）

| AeroHub 职责 | 来源 | 状态 |
| --- | --- | --- |
| Tool（任务入口：语言目标→主动搜索→语义确认） | AirHunt 全链编排 | 待实现 |
| Planner 能力（探索规划+观察点次序） | `exploration_manager` + `sop_solver` | 待 ROS 2 源码迁移 |
| Perception 能力（开放词汇分割+3D 价值图） | 感知侧 Python 栈 | 部分可与仓库推理引擎对接（见第 4 节） |
| State Estimator 能力 | 上游无（伪 odom） | 必须换 AS2/PX4 状态源 |
| Behavior 能力 | 上游无（直驱） | 必须由 AS2 承担（FollowTimedPath/velocity 类） |

## 4. 复用决策（对照 `src/basic_function/inference/models/` 已有实现）

| 上游组件 | 仓库已有 | 决策 |
| --- | --- | --- |
| vendored groundingdino（IDEA-Research 原版裁剪 + swint_ogc.pth） | `grounding_dino/`（Transformers 官方 tiny 快照引擎，boxes-only） | 权重与实现均不同（ogc .pth vs tiny safetensors），**不能静默互换**；迁移时按算法归属保留上游实现于 upstream，或经等价验证后换仓库 Engine——待定，留待 Adapt 阶段证据决策 |
| open_clip ViT-B-32 (laion2b_s34b_b79k) | `clip/`（ViT-L/14 相似度 worker，CityNav 用） | 模型不同；上游语义（sim_sum、聚合方式）保留在调用方。若服务化需在 clip worker 增加 B-32 alternative，不改既有 L/14 契约 |
| Qwen3-VL via DashScope（DASHSCOPE_API_KEY） | `vision_language/`（含 Frames 变体：调用方持上游 prompt、批量帧请求） | 按 uav-analyze 已有规则：公网访问收口到工作站侧单一云代理，算法包只与代理交换 JSON 话题；frames 变体形态匹配；声明不可对标论文数值 |
| vendored sam2（官方裁剪 23 文件） | `grounded_sam/` | 同 groundingdino 处理：先按算法组件保留，等价验证后再谈复用 |
| `third_party/sop_solver`（FALCON@312eb4d + 本地改动） | 无 | 随 upstream 子模块整体引入；**因存在上游本地改动（fractional-second budget 等），不可单独替换为 FALCON 子模块**；UPSTREAM.json 同时记录 fuel_ws@646473c、3dmem@e0eb01c 渊源 |

## 5. 迁移卡点清单

规范级（违反仓库铁律，必须解决才能进入验证）：

- **K1 执行链直驱**：第 2 节所述伪 odom + setVehiclePose 链。改造方向：规划输出
  PositionCommand 流 → 时间化轨迹（FollowTimedPath）或速度行为（AS2）→ PX4 SITL 执行；
  伪 odom 仅留离线基线。
- **K2 ROS 1 → Humble 源码迁移**：13 个 catkin 包（active_perception、airhunt_bridge、
  bspline、bspline_opt、exploration_manager、path_searching、plan_env、plan_manage、
  poly_traj、pose_controller、quadrotor_msgs、traj_utils、waypoint_generator）。
  catkin→ament、quadrotor_msgs 自定义消息重建、launch/参数体系重写。重大工作量，
  按 `uav-adapt-ros` ROS 1→Humble 专项规则执行。
- **K3 云端 VLM 直连**：DASHSCOPE_API_KEY 依赖（run.py 强制检查）。收口云代理，
  key 不进仓库；单请求图片数等请求级限制在契约锁定前实测。
- **K4 vendored 改版代码**：sop_solver 有上游本地修改；groundingdino/sam2 为裁剪版且
  UPSTREAM.json 未记录其上游（仅记录 fuel_ws/3dmem/sop_solver）。随子模块整体引入，
  内部 vendored 不单独子模块化；归属在卡片 manifest 中声明。

工程级（影响计划与资源）：

- **K5 场景资源**：打包场景 CabinLake 来自外部 HF 数据集（Kyaren/UAV-ON-envs-train，
  GB 级），episode 与初始位姿强耦合（init_x/y/z 与 episode.json start_position）；
  按 config/resources.yaml 登记后再谈部署。
- **K6 GPU 与带宽**：SAM2-L+G-DINO+CLIP 同进程（server.py 顺序加载）显存预算、
  3 相机×(RGB+depth)+DepthPerspective 7 路 480×480 图像带宽——4090 实测项。
- **K7 坐标链**：ENU/NED、Z 取负、绕 Z 旋 π/2、depth_scale 1.00117325（特调值）——
  迁移时以显式变换链文档化，逐项用非恒等样例验证（uav-adapt-ros 必查契约表）。
- **K8 Py2 残留**：6 个 script（calc_fov/cost_function/dist_to_line/calc/polyfit_predict/
  traj_opt .py）为 Python 2 print 语法，非活动代码；迁移时确认死代码后删除或移植，
  不得作为 ROS 2 代码迁入。

合规级：

- **K9 许可证缺失**：上游根无 LICENSE（见顶部记录）。引用（gitlink）本身可行，
  逐字复制适配层或对外分发前需上游澄清。

基线轮新增工程级卡点（2026-11-28，4090 服务器）：

- **K10 sensor_bridge.py shebang CRLF（致命，唯一）**：ros_ws 内 24 个 CRLF 文件中唯一致命的是
  `airhunt_bridge/scripts/sensor_bridge.py`——roslaunch 按 shebang 直执行，`\r` 进入解释器
  路径（`/usr/bin/env: 'python3\r'` exit 127）。launch XML、被 import 的 py、package.xml
  的 CRLF 均已证实无害。修复走树外 src_ext 真目录复制 + 全量去 CR + 软链替换，不碰只读树。
- **K11 exploration_node astar init length_error（偶发，2026-11-28 已排除源码假设）**：全链 dry-run
  （outputs/navigation-20261127-235926 轮）在 Astar::init 的 _M_default_append 处 abort
  （allocate_num_=-1 → resize((size_t)-1)）。diag3–13 排障：XML 四参显式类型且确在
  exploration_node 元素内（24–180 行）；同 nh 的 manager/*、sdf_map/* 读参全部成功；
  **活体探测（fresh roscore + 真实 roslaunch 同参数）未复现崩溃**，节点越过 astar init 进入
  sdf_map/FSM 等待态，param server 上四参活体类型全部正确（int/float/float/float，与 XML
  一致）。**2026-11-28 闭环轮（outputs/navigation-20261128-010849，clean master + 官方链）
  再次未复现**：astar 初始化正常，节点连续 6 轮 PLAN_TRAJ/PUB_TRAJ/EXEC_TRAJ 直至 FINISH。
  定性：该轮 master 脏状态等一次性环境因素，非源码/launch 缺陷；ASTAR_DBG/守护块方案
  保留备用（读参正常时 no-op）。
- **K13 云端 VLM 鉴权依赖（工程事实，闭环的决定性门）**：上游语义确认链路 =
  本地 SAM2/GDINO 分割 → **云端 Qwen3-VL（DashScope 百炼）** 判定“这就是目标” → FSM
  WAIT_TRIGGER→FINISH。服务器 `.env` 的 `DASHSCOPE_API_KEY` 初始为占位符
  `sk-nokey-placeholder`（11-27 为绕过 import 自检临时置入），VLM 每次调用 401
  （perception.log 有 `openai.AuthenticationError: Error code: 401`），FSM 永远卡
  WAIT_TRIGGER 至 timeout，`completed` 恒 false。**补入真实 key 后一轮 43.2s 即
  `completed=true`、退出码 0**：机械层（无 key）可跑通但语义层不可完成，key 是闭环的必要
  条件而非优化项。key 只落服务器树外 `.env`，不入库、不进交付物。
- **K12 RoboStack/micromamba 环境调用规范（工程事实）**：服务器无 /opt/ros，ROS 全在
  micromamba env；`micromamba run -p <父前缀>` 前缀错误不可用，正确咒语 =
  `export PATH="$E/bin:$PATH"; source "$E/setup.bash"`（$E=.runtime），包解析另 source
  ws devel/setup.bash；无 master 时 rosparam 慢重试会拖爆 ssh 超时，等 master 用
  `ss -tln` 轮询 11311。

## 6. 本机已完成检查（2026-11-27，Windows，无 GPU/ROS）

- 上游 HEAD 与子模块 checkout 一致：d520a25907976f78aeba61eaf31445253fd030d8。
- Python 语法检查 37 文件：31 通过、6 失败（全部为 Py2 print 残留，见 K8）。
- 配置引用检查 5 项全通过（launch `$(find …)` 展开、perception/mapping 相对路径）；
  `sam2_model_config` 为 hydra config_name（经 sam2 包搜索路径解析），非文件系统路径；
  2 个权重引用为运行时资源（不入库）。
- ROS 1 包清单 13 个（第 5 节 K2）。
- 证据：`log/airhunt-static-20261127/static_check.py` + `static_check.json`。

## 7. 目标落点（接入设计）

```
src/tool/navigation/planner/airhunt/
├── upstream/          # AirHunt 子模块（已接入，d520a25）
├── ros2_adapter/      # 执行链适配（已实现并双飞绿：as2_exec_proxy + pos_cmd_relay；K2 Humble 算法迁移未开始）
└── README.md          # 本文件
```

推理侧不复制算法：G-DINO/SAM2/CLIP 若服务化，走 `basic_function/inference/models/`
既有 alternative 形态；Qwen 走云代理。感知栈（scene.py/reasoning.py）属算法本体，
保留在 upstream，不迁移到 inference。

## 8. 验收状态（如实）

| 项 | 状态 |
| --- | --- |
| 上游架构分析 + 接入设计 | 完成（本文件，静态证据） |
| 子模块接入（gitlink + .gitmodules） | 完成（未提交，待授权） |
| 本机静态检查 | 完成（第 6 节） |
| ROS 1 离线基线（RoboStack 环境） | **闭环跑通**（2026-11-28 4090 服务器：13 包构建全绿；K10 CRLF 修复后官方链完整跑一轮 episode——VLM 确认成功、FSM 走到 FINISH、`completed=true`、退出码 0、43.2s/21.75m/落点距标注 1.77m；服务器轮记录见 PROCESS.md 阶段 4） |
| ROS 1→Humble 迁移 | 未开始 |
| 云代理接入（Qwen） | 部分（基线用 DashScope 直连已通；仓库侧单一云代理未做） |
| GPU 感知栈实测 | 已通过（基线轮：SAM2-L + GDINO + Qwen3-VL 三调用全部 api_success，感知 60 帧缓冲） |
| AS2/PX4 执行链改造 | 已实现并双飞绿（ros2_adapter/airhunt_exec_adapter：as2_exec_proxy v3-clock 55739bcb + pos_cmd_relay bc56b5a0 + adapter_navigation.launch；TCP 28502 → AS2 follow_path；2026-11-28 M2 双飞 9 段 goal 全接受、final_dispatched、Land SUCCESS、距目标 0.93m） |
| AirSim+PX4 SITL 闭环验收 | 已通过（M2 双飞：completed=true、sim_clock age 0.008–0.019s；证据 /data/wjb/airhunt-m2/evidence/m2-flight2-55739bcb/；仓库化形态仓库树为源的首飞待跑） |
| 仓库化部署（catalog 仓库树为唯一运行源） | 本轮完成（demo deployment/airsim/demos/airhunt_cabinlake/：README 七要素 + airhunt_launch.py + airhunt_flight.sh + verify + fleet + settings；upstream 子模块工作树 LF 归一；服务器 ws 软链改指仓库树；实飞证据落 log/airsim/） |
| 能力卡片 | 未创建（规则：卡片只对应真实实现） |
