# RMADER 双机机载组件

此配置在 PC 上为每架飞机启动一个 ROS 2 Humble 容器。每台容器运行自己的 RMADER/NLopt 规划器、AS2 平台、估计器、控制器、运动 Behavior 和轨迹适配器。两架飞机在共享 ENU 世界系中交换占用轨迹。对端取得的是原生 RMADER 发布的轨迹，规划器根据本机 `FollowTimedPath` 的执行回执提交轨迹。[组件清单](component.yaml)

能力卡 `planner.rmader-pair` 登记在规划器目录中。两种输入均使用 `rmader_msgs/msg/DynTraj`。当 `is_agent` 为真时，消息描述另一架飞机计划占用的空间和时段；为假时，消息描述已知运动障碍物的位置函数和尺寸。能力类型表分别定义这两种接口，供其他组件按数据含义匹配。[双机能力卡](../../../../cards/planner/rmader-pair.yaml) · [能力类型表](../../../../cards/capability-types.yaml)

## 构建本地版本

在 AeroHub 仓库根目录使用带 PyYAML 的 Python 3 和支持 Linux 容器的 Docker Compose。当前原生输入来自已迁移到 Humble、含 NLopt 2.7.1 的 RMADER 工作树，包含 `ros2/docker/Dockerfile` 和初始化后的 `submodules/separator`。首次在线构建会校验并缓存依赖。已有依赖缓存和固定的基础镜像时，可以传入 `--offline`。机载镜像标签由 [swarm.yaml](swarm.yaml) 定义。

```powershell
$demo = 'deployment/airsim/demos/rmader_pair'
python "$demo/build.py" --native-source "$env:RMADER_NATIVE"
```

双机入口按 AeroHub v0.1.1 清单的摘要锁定机载镜像 v0.1.1 和飞控镜像 v0.1.0。该机载版本包含与飞控固件匹配的 `VehicleStatus` 消息，任务站用它确认两架飞机的起飞前检查。飞控保留 GPS、IMU 和里程计。任务直接接收已知障碍物轨迹，关闭飞控侧额外的相机与激光雷达 ROS 采集进程。[发布清单](../../../releases/v0.1.1.json)

`RMADER_NATIVE` 指向本机迁移源码目录。上游基线是 `mit-acl/rmader@c8d01dbeff228bba0a764f22d5c40c9a623bc6d2`，本地工作树包含该基线以外的源码修改。正式分发需要先将迁移提交发布到可访问的 Air-Suck Fork，再按开发者规范登记 `.gitmodules`，将父仓库的 `src/tool/navigation/planner/rmader/ros2_adapter/native` 锁定到该提交并填写组件清单中的 `source.revision`。构建入口的默认源码位置已指向这个预留路径。[外部依赖管理](../../../../docs/开发者贡献指导.md#external-dependencies)

## 双容器地面检查

以下 PowerShell 命令在仓库根目录运行。`prepare.py` 要求新的输出目录，每次生成独立的 Compose 项目、执行会话、两机配置与各自的执行状态目录。

```powershell
$demo = 'deployment/airsim/demos/rmader_pair'
$run = 'dev/rmader/run-01'
python "$demo/prepare.py" "$run"
docker compose -f "$run/compose.yaml" up -d
Get-Content -Raw "$demo/check_graph.py" | docker compose -f "$run/compose.yaml" exec -T drone0 bash /opt/rmader-aerohub/entrypoint.sh python3 -
docker compose -f "$run/compose.yaml" down
```

运行检查时，两台机载容器应同时在线。`check_graph.py` 对两架飞机分别检查规划器、适配器、里程计节点、对端规划器对本机轨迹的订阅，以及本机执行 Action。成功时输出 `"passed": true` 并以 0 退出。运行时挂载项只有只读的 `settings.json` 和各机可写的 `claims` 目录。原会话重启时保留该目录，以便适配器识别已执行过的请求。新任务使用新的输出目录。

在仓库根目录用以下命令验证同一镜像内的原生规划、动态障碍输入、执行回执和多容器通信。结果写入新的目录。

```powershell
python "$env:RMADER_NATIVE/ros2/verify.py" dev/rmader/native-01 --image aerohub/rmader-pair:local
```

## 接入 Blocks 和 PX4 SITL

| AirSim 车辆 | AS2 命名空间 | RMADER 命名空间 | 默认 PX4 系统 ID |
| --- | --- | --- | --- |
| Drone0 | /drone0 | /agent_1 | 135 |
| Drone1 | /drone1 | /agent_2 | 136 |

完整任务还需要 AirSim 1.8.1 Blocks、每机独立的 PX4 SITL 和 DDS Agent、共享的 ROS 仿真时钟及任务客户端。启动时让 Blocks 使用本轮生成的 `settings.json`。该配置给出两机的端口、系统 ID 和出生点。初始朝向为零，南北与东西位置按 AirSim NED 和规划器 ENU 转换，默认东西间距为 8 m。

与已有飞行仿真连接时，用 `prepare.py <新目录> --network <已有网络> --domain <ROS域ID>`。两台机载容器、飞控 DDS 端和任务客户端需要能够在同一 ROS 域通信，并使用同一 `/clock`。独立地面检查默认域为 83，也可用 `--subnet` 指定空闲的 Docker 子网。

任务客户端通过 AS2 起飞并确认两机悬停及新鲜里程计后，调用各 `/agent_N/activate`，等待各自初始悬停轨迹获执行确认，再向 `/agent_N/term_goal` 发布世界系目标。已知运动的障碍物由外部预测器在 `/trajs` 上发布 `rmader_msgs/msg/DynTraj`，使用与场景相同的运动函数、包围盒和时钟。收尾需确认两架飞机均完成任务、落地，且飞控已上锁（disarmed）。

## 复跑双机飞行

在 AeroHub 根目录运行。先用 `--plan-only` 检查两种工况。它只写本轮的机群拓扑、AirSim settings、Compose、DDS 配置和任务计划。每次使用新目录。

以下命令中的 `python` 指已加载仓库宿主依赖的 Python 3.12。依赖版本由根目录的 `uv.lock` 管理。Windows 上可先用 `uv sync --frozen --python 3.12` 准备环境，再激活 `.venv\Scripts\Activate.ps1`。

```powershell
$flight = 'deployment/airsim/demos/rmader_pair/flight.py'
python $flight crossing dev/rmader/plan-cross --plan-only
python $flight moving-obstacle dev/rmader/plan-cube --plan-only
docker compose -f dev/rmader/plan-cross/compose.yaml config --quiet
docker compose -f dev/rmader/plan-cube/compose.yaml config --quiet
python -B src/tool/navigation/planner/rmader/tests/test_flight_entry.py
```

完整飞行仿真使用 Windows、Docker Desktop 的 Linux 容器、安装了 PyYAML 和 msgpack 的宿主 Python，以及编译好的 AirSim 1.8.1 Blocks 和 UE4.27 编辑器。移动方块还需要同目录下的 `UE4Editor-Cmd.exe` 与引擎的 PythonScriptPlugin、EditorScriptingUtilities。将 `airsim_source` 和 `ue4_editor` 指向本机安装位置，也可在命令行传入 `--blocks <含 Blocks.uproject 的目录> --editor <UE4Editor.exe 路径>`。每轮复制一份 Blocks 工程，在副本中启动窗口，移动方块只写入副本地图。[资源配置说明](../../../../config/README.md)

按上文重新构建含工作站任务的 RMADER 镜像。飞控复用仓库发布的固定版本，首次运行可从刚生成的计划读出并准备确切镜像。确保 Blocks RPC、两台 PX4 的 TCP 和 UDP 端口可用，然后依次运行，两轮使用不同输出目录。

```powershell
$plan = Get-Content -Raw dev/rmader/plan-cross/flight-plan.json | ConvertFrom-Json
docker pull $plan.board_image
python $flight crossing dev/rmader/flight-cross-01
python $flight moving-obstacle dev/rmader/flight-cube-01
```

入口为每机启动独立的机载容器和 PX4 SITL/DDS Agent，另起一份仿真时钟和一个工作站任务容器。工作站与机载端使用同一组件镜像和执行会话。起飞前核对实际加载的车辆、PX4 GPS 延迟读回、对端轨迹订阅、里程计、飞控预检和解锁前空轨迹被拒的 Action 往返。宿主运行共享机群俯视跟踪器。结束或异常退出时，入口关闭本轮的 Compose 项目和私有场景。

| 工况 | 飞行任务 | 通过条件 |
| --- | --- | --- |
| `crossing` | 两机从东西相距 8 m 的位置起飞，在 2 m 高度交换目标 | 90 s 仿真时间内，两机的里程计与 AirSim 真值均满足各自目标 0.25 m 内同时保持至少 1 s。两条执行 Action 成功，规划修订与执行回执对应；交叉段两机包围盒净距大于零，真值采样间隔至多 0.5 s。 |
| `moving-obstacle` | 同样的交换任务。中央加入边长 0.60 m 的实体方块，在 2 m 高度沿南北方向往复，振幅 1.40 m、周期 8 s | 满足上一行，并确认场景方块到达航线两侧、实测位置与发布的已知运动一致。两机各自相对方块的最小包围盒净距均须大于零。 |

两轮都检查从起飞前到降落前的碰撞时间戳、飞行中的 AS2/PX4 运动指令、停止确认、降落和两机上锁。净距按相邻观测间的线性扫掠计算。方块用例验证已知运动预测输入。两条命令均使用默认通信配置。

每轮先看 `flight-result.json`，整轮连同相机检查和资源回收成功才记为 `passed`。核查轨迹、净距、碰撞、落地上锁和失败阶段看 `evidence/pair-result.json`。逐次规划与执行事件在 `evidence/events.jsonl`，另有镜像 ID、两机 GPS 读回、DDS 图、动态相机状态及服务日志。启动早期失败也会保留宿主错误与此前已产生的文件。

2026-11-30 在 Linux RTX 4090 上，分别用时间窗修复前、后两份本地迁移源码构建机载镜像。两版都通过了 9 项规划与接口回归和双机上锁地面检查。以下飞行仿真使用相同的地图、任务和验收条件。耗时从发布交换目标起算，净距取整个交换段的包围盒最小值。

| 机载版本 | 工况 | 任务结果 | 双机净距 | Drone0 / Drone1 对方块净距 |
| --- | --- | --- | --- | --- |
| 修复前 | 普通交换 | 31.28 s 达标 | 0.685 m | 无方块 |
| 修复前 | 动态方块，第 1 次 | 90 s 超时，Drone1 绕行后停住 | 0.577 m | 0.688 / 0.607 m |
| 修复前 | 动态方块，第 2 次 | 31.44 s 达标 | 2.663 m | 0.685 / 0.511 m |
| 修复后 | 普通交换 | 29.89 s 达标 | 0.718 m | 无方块 |
| 修复后 | 动态方块，第 1 次 | 17.10 s 达标 | 2.770 m | 0.586 / 0.545 m |
| 修复后 | 动态方块，第 2 次 | 31.49 s 达标 | 2.590 m | 0.656 / 0.767 m |

修复前的超时轮中，Drone1 的避碰检查把时间窗外的相邻轨迹段也算了进去，导致与 Drone0 的冲突误判。旧轨迹走完后，Drone1 一直在等待下一条可执行轨迹。修复将每段曲线裁剪到实际检查时间窗，保留原安全间距。用同一批记录重放，原先被撤回的 75 条候选全部通过；回归中的窗内相交、贴边和对端停在终点的碰撞用例均被拒绝。

六轮飞行从起飞前到降落前均无新增碰撞记录，两机最后均落地上锁。四轮移动方块飞行均实测到方块横穿航线。飞行使用默认通信配置，15 ms 对端通信延迟的结果来自独立的规划器通信测试。正式交付还需发布并锁定迁移 Fork，然后从干净检出构建和复飞。

### 在 Linux GPU 主机验证

Linux 入口使用原生 Docker bridge、NVIDIA 容器运行环境和独立的 Xvfb 显示。每次运行创建单独的 Compose 项目。AirSim RPC、PX4 TCP、控制 UDP 和 DDS 均留在项目网络内。宿主的相机跟踪器通过 bridge IP 读取本轮场景。并行运行前核对已有任务的 GPU、CPU、内存、磁盘余量及运行节奏。选择空闲的 ROS 域，可用 `--subnet` 指定空闲子网。

机载镜像应从当前版本重新构建。Linux 场景镜像接收 UE4.27 为 Linux x86-64 打包的 AirSim 1.8.1 Blocks 运行目录，其中包含 `Engine/` 和 `Blocks/`。两种工况都加载 `/Game/FlyingCPP/Maps/FlyingExampleMap`。普通版使用无方块地图。障碍版先在私有工程副本用本目录的 `prepare_cube.py` 加入方块，再打包同名地图。可以用下面的命令封装已有的两份打包结果，参数为各自的 LinuxNoEditor 目录。

```bash
demo=deployment/airsim/demos/rmader_pair
docker build -f "$demo/Dockerfile.scene" -t rmader/blocks:crossing "$BLOCKS_LINUX_BASELINE"
docker build -f "$demo/Dockerfile.scene" -t rmader/blocks:cube "$BLOCKS_LINUX_WITH_CUBE"
python3 "$demo/flight.py" crossing dev/rmader/ground-linux-01 --linux-scene-image rmader/blocks:crossing --domain 91 --ground-only
```

地面模式实际启动两套 PX4 和机载节点，检查场景身份、GPS、图连接、空轨迹被拒、两机上锁状态以及连续 5 秒的时钟与里程计。结果写入 `ground-summary.json` 和 `evidence/ground-result.json`。确认地面通过且其他任务运行正常后运行飞行工况。各命令可加 `--plan-only` 仅检查生成配置。

```bash
python3 "$demo/flight.py" crossing dev/rmader/cross-linux-01 --linux-scene-image rmader/blocks:crossing --domain 91
python3 "$demo/flight.py" moving-obstacle dev/rmader/cube-linux-01 --linux-scene-image rmader/blocks:cube --domain 91
```
