# AirHunt CabinLake 主动语义搜索闭环 Demo

Library：`src/tool/navigation/planner/airhunt`（上游 AirHunt，RA-L 2026）。
本 Demo 用 catalog 仓库树作为唯一运行源，在 AirSim 双实例拓扑里完成
"语义目标描述 → ROS1 主动探索规划 → AS2/PX4 真实闭环飞行 → 落地"。

> **架构定位（重要）**：上游 13 个 ROS1 包尚未迁移 ROS 2（迁移卡点 K2）。
> 本 Demo 是 **ROS1 基线对照形态**：感知+规划跑在上游 ROS1/Noetic 栈
> （RoboStack 形态），通过 TCP 28502 把轨迹交给 ROS2 侧 `airhunt_exec_adapter`
> （`as2_exec_proxy` → AS2 follow_path → PX4）。它不是 K2 迁移的交付形态，
> 仅作为迁移前的行为基线与真机链路验证。

## 状态

- 2026-11-28 M2 双飞绿（飞行日脚本形态，proxy v3-clock 补丁线
  `55739bcb`，证据 `服务器 /data/wjb/airhunt-m2/evidence/m2-flight2-55739bcb/`）。
- 本目录为同一链路的 **仓库化形态**：AS2 侧文件（`as2/run.py`、`config/as2`、
  fleet）与 adapter（proxy/relay/launch）全部改从 catalog 仓库树读取；
  上游 ROS1 包由仓库 `upstream/` 子模块 checkout 提供（服务器 ws 软链指向）。

## 前置资源

| 资源 | 说明 |
| --- | --- |
| `onboard_computer:v0.1.2` | AS2 compute/proxy 容器底座（含 Humble + aerostack2_ws） |
| vehicle/sensor/clock 容器 | PX4 SITL、sensor 桥、platform_clock_bridge（`/clock` 50Hz） |
| AirSimNH 二进制 | 飞行 sim（windowed，`:10`）与 ghost sim（offscreen）共用 |
| ROS1 catkin ws | 13 上游包 + adapter 软链到仓库树后 catkin build 的 devel 空间（`/data/wjb/airhunt-ws`） |
| ROS2 合成 ws | AS2 follow_path 后端编译产物（compute/proxy 容器只读挂载，默认 `/home/wjb/flowpilot-task-20261124/ros_ws-pr-20261125`） |
| micromamba 运行区 | ghost sim/perception/recording/planner 的宿主 Python 3.11 |
| `AIRHUNT_ASSETS/.env` | `DASHSCOPE_API_KEY`（K13，云端 VLM，不入库 K3）、权重路径、HF 缓存 |
| 模型权重 | `sam2.1_hiera_large.pt` + `groundingdino_swint_ogc.pth` |
| episode | `upstream/examples/cabinlake_umbrella/episode.json`（CabinLake 场景，目标 umbrella） |

环境变量（全部有默认值，见脚本头）：`AIRHUNT_REPO_ROOT`、`AIRHUNT_ROS2_WS`、`AIRHUNT_WS`、
`AIRHUNT_ASSETS`、`AIRHUNT_RUNTIME`、`AIRHUNT_AIRSIM_BIN`、`AIRHUNT_RUN_DIR`。
其中 `AIRHUNT_ROS2_WS` 是 compute/proxy 容器挂载的 ROS2 编译产物路径；`AIRHUNT_WS` 是
launcher（Phase D）读取的 ROS1 catkin ws。

## 运行拓扑

```
[飞行 sim AirSimNH :10 windowed 45471]──PX4 TcpPort 4780──▶[vehicle 容器 PX4 SITL]
        ▲ SpringArmChase 视角                                     │ uXRCE
[ghost sim CabinLake offscreen 41451]◀──setVehiclePose──[sensor_bridge(ROS1)]◀──┐
        │ RGB/depth 3 相机                                ▲ 伪odom(真值回灌)  │
        ▼                                                │                  │
[perception aihunt.server (SAM2+GroundingDINO+Qwen-VL)]   │                  │
        ▼ 价值图/视点                                     │                  │
[exploration_manager (ROS1 FUEL 系规划)]──/planning/pos_cmd──[pos_cmd_relay]──┘
        │                                        (odom_feed=true)
        ▼ TCP 28502 轨迹段
[as2_exec_proxy (ROS2, 仓库树)]──follow_path action──▶[AS2 compute 容器]──▶ PX4
```

端口约定：飞行 sim RPC 45471、ghost sim RPC 41451、ROS master 11311、
proxy TCP 28502、PX4 4780。两个 sim 实例必须同时存活：flight = AirSimNH（.env
AIRHUNT_AIRSIM_BIN，PX4 物理），ghost = CabinLake-Linux-Shipping（.env
AIRHUNT_ENV_EXECUTABLE，ComputerVision 纯视觉）——同名≠同构建，混用则感知帧流为零。

## 地面检查（不解锁）

ROS1 侧自检回环（不接 AS2，不飞行）：

```bash
source "$AIRHUNT_WS/devel/setup.bash"
# relay_only.launch + self_test:=true：relay 内置 3 段轨迹回环
roslaunch airhunt_exec_adapter relay_only.launch self_test:=true
```

通过判据（M1 selftest 口径）：`relay summary: segments=3 tcp_sent=3
tcp_dropped=0`、`loopback summary: lines=3 segments=3 points=4`、
seg1–3 closed。ghost sim 与 AS2 栈都不需要。

另可单独核 `/clock` 与容器栈：`airhunt_verify.sh` 的 `sim_clock_*` 两门
在飞行前为 FAIL 属预期（无 proxy-status 时它读不到），仅供飞行后判阅。

## 完整运行

```bash
bash deployment/airsim/demos/airhunt_cabinlake/launch_airhunt_flight.sh   # 后台
tail -f "$AIRHUNT_RUN_DIR/airhunt-flight-run.log"                          # 跟随
bash deployment/airsim/demos/airhunt_cabinlake/airhunt_verify.sh           # 验收
```

`airhunt_flight.sh` 五阶段：A 重开飞行 sim+vehicle+sensor（fresh userdir）→
B compute 容器（仓库树 fleet/config，等 follow action）→ C `/clock` 硬门 +
proxy 容器（仓库树 proxy 脚本，K12 origin 现算）→ D 仓库树 `airhunt_launch.py`
（ghost sim + ROS1 全链，M2_INIT_* 交叉校验）→ E 轮询 result 并打摘要。
飞行产物落在 `$AIRHUNT_ASSETS/outputs/navigation-<ts>/`（本仓库 `log/airsim/`
存验收摘要与证据索引，不入库大文件）。

## 停止方式

```bash
docker rm -f wjb-repo-compute wjb-repo-proxy        # AS2 侧
docker stop wjb-fppr1125-vehicle wjb-fppr1125-sensor wjb-fppr1125-clock
pkill -KILL -x AirSimNH                             # 两个实例一起退
pkill -f airhunt_launch.py                          # 紧急停 ROS1 栈（launcher 自身会收尾）
```

正常结束由 `airhunt_launch.py` 的 finally 负责收 ROS1 全组并抓最终相机帧；
飞行 sim/容器需按上面命令手动回收。异常轮后重飞前必须走完整 Phase A
（fresh userdir），否则 PX4 不回 spawn 点。

## 通过条件

`airhunt_verify.sh` 全 PASS：

- `proxy_state=LAND`、`dispatches>0`、`final_dispatched`、`land_started`
- `completed=true`（episode 判定：目标语义确认 + 返航完成）
- `sim_clock_present` 且 `sim_clock_fresh<2.0s`

附加事实（记录用，不作门）：dispatches/rejected/active_tid/revision/
error/land_error/disarmed/disarm_skipped/flight_done、`planner.log` 的
`segment closed` 计数、`trajectory.png`/`final-camera.png` 人工复核。

## 未覆盖

- K2：13 上游 ROS1 包 → ROS 2 Humble 迁移（本 Demo 为基线对照形态）。
- 真机（仅 AirSim 仿真）；其他场景/episode（仅 CabinLake umbrella episode 6）。
- 多机；ghost sim 感知画质标定；`component.yaml` 完整契约（现用共享
  `as2/run.py` 直驱形态）。
- 上游许可证缺失（K9）：分发前需向上游确认，见 Library README。
