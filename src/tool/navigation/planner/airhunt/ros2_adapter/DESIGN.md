# AirHunt 执行链适配层设计（ros2_adapter）

> 2026-11-28。本目录是契约 README 第 7 节预留的适配层落点，**纯新增，零改动**
> （不改 upstream/ 任何文件，不改本仓既有代码）。上游树 `/data/wjb/AirHunt` 只读纪律不变。

## 1. 约束

- 上游 AirHunt（ROS 1 Noetic，d520a25）代码与 launch 一律不改、不删、不重排。
- 本仓 aerohub 既有代码不改；本目录（ros2_adapter/）新增适配包是唯一落点。
- 跨 ROS 版本不引入通用 ros1_bridge（仓库纪律，docs/项目简介.md:802）；
  走仓库既有先例：**TCP/逐行 JSON 代理**（CAT-ORA 127.0.0.1:28500、
  Swarm-Formation 28501 同构，本适配层用 28502）+ 必要时**双份 msg**
  （先例：src/planner/super/ros2_adapter/native/mars_uav_sim/mars_quadrotor_msgs/
  已含 PositionCommand 的 ROS1/ROS2 双份定义）。

## 2. 上游执行链事实（为什么必须适配）

全链位姿源唯一，且是伪造的：

```
traj_server ──/planning/pos_cmd──▶ pose_controller ──伪装 odom──▶ /simulator/odom
（B样条时间采样）  (PositionCommand)   （把命令当位姿）        │
                                                        ├─▶ exploration_node(/odom_world remap)
                                                        ├─▶ traj_server(/odom_world remap)
                                                        ├─▶ waypoint_generator(~odom remap)
                                                        └─▶ sensor_bridge.setodom_cb
                                                             └─▶ 10Hz: simSetVehiclePose(pose, True) 瞬移
                                                                  + simGetImages×7 渲染
```

- `pos_cmd` = quadrotor_msgs/PositionCommand：header.stamp + position + velocity +
  acceleration + yaw + yaw_dot + trajectory_id/flag（ros_ws/src/quadrotor_msgs/msg/）。
  **它本身就是时间化轨迹采样流**，不是阶跃指令。
- pose_controller（ros_ws/src/pose_controller/src/pose_controller.cpp）把 position 直接
  填进 nav_msgs/Odometry、姿态由加速度+yaw 构造，100Hz 定时发布——飞机从未真实运动。
- sensor_bridge（airhunt_bridge/scripts/sensor_bridge.py:31-44,235-243）订阅
  `/simulator/odom`，做 ENU→NED 换轴（px=y, py=x, pz=−z）+ quat_enu_to_ned +
  rotate_quat_z(π/2)，主循环 10Hz `simSetVehiclePose(pose, True)` 瞬移后渲染。
  **注意：换轴发生在 sensor_bridge 内部**，即上游约定 `/simulator/odom` 是 ENU world 系。

## 3. 本仓对接面事实（勘察 2026-11-28；全文归档 dev/airhunt-20261127/as2-stack-survey-20261128.md）

- 执行入口：action `/drone0/follow_timed_path`（自研 FollowTimedPath，
  goal=uav_planner_interfaces/TimedPath）；首段 send_goal_async，重规划段走 modify 服务
  `follow_timed_path/_behavior/modify`，停止 `follow_timed_path/_behavior/stop`。
- TimedPath：generated_at/valid_from(Time) + points[]（time_from_start(Duration) +
  position + velocity + acceleration + yaw）+ interface_version/task_id/frame_id/
  is_final/valid_fields/max_speed。**与 PositionCommand 字段一一对应**。
- 行为服务端校验首点连续性后 ACCEPT_AND_EXECUTE（follow_path_extended.cpp:73-88）。
- 起飞/降落：as2_msgs/action Takeoff(takeoff_height,takeoff_speed) / Land(land_speed)；
  Disarm 无 action，走服务 set_arming_state(SetBool=false)。
- 真实遥测：`/drone0/sensor_measurements/odom`（nav_msgs/Odometry，ENU）、
  `/drone0/fmu/out/vehicle_odometry`（px4_msgs）；相机
  `/drone0/sensor_measurements/<cam>/{rgb,image|depth_planar/image|camera_info}`。
- namespace：全节点 `-r __ns:=/drone0`；QoS：传感器/反馈一律 SensorDataQoS。
- 证据等级说明：as2_msgs 各 action 的字段清单以仓内调用代码为证据（本仓
  as2/aerostack2 子模块为空目录）。【2026-11-28 补验完成】执行接口已独立为
  本仓 uav_planner_interfaces（src/planner/interfaces/），不走 as2_msgs——子模块
  空目录对 M2 不构成阻塞；TimedPath/TimedTrajectoryPoint/FollowTimedPath 全字段
  原文已在服务器 overlay 核对并回写勘察报告（含 frame_id 为 fixed vehicle-local
  ENU、proxy 需世界→起点局部平移的 M2 注意项）。

## 4. 适配层架构（三个新组件 + 一个顶层 launch）

```
ROS1 (Noetic, RoboStack env)                TCP 127.0.0.1:28502            ROS2 (Humble, AS2)
┌────────────────────────────┐   JSON 轨迹流  ┌──────────────┐  TimedPath  ┌─────────────────┐
│ pos_cmd_relay.py (新增节点) │ ────────────▶ │  exec_proxy  │ ──────────▶ │ /drone0/         │
│  订 /planning/pos_cmd       │               │  (rclpy 节点) │             │ follow_timed_path│
│  trajectory_id 变化→新段    │ ◀──────────── │  Takeoff/GoTo │             └─────────────────┘
│                            │  JSON odom 回流 │  编排+回传    │ ◀── /drone0/sensor_measurements/odom
│  发布 /simulator/odom (ENU) │ ◀──────────── │              │
└────────────────────────────┘               └──────────────┘
        │（原样被下游消费）
        ├─▶ exploration_node / traj_server / waypoint_generator   ← 拿到真实反馈
        └─▶ sensor_bridge → simSetVehiclePose(真实位姿) + 渲染      ← 相机画面对齐真值
```

- **pos_cmd_relay.py**（ROS1 侧，Python/rospy，包 `airhunt_exec_adapter`）：
  1) 订阅 `/planning/pos_cmd`，按 trajectory_id/flag 切段，缓冲为段轨迹，逐点转 JSON
  行写 TCP（28502）；2) 从 TCP 读 AS2 侧回流的真实 odom（JSON），转 ENU world 系
  nav_msgs/Odometry 发布 `/simulator/odom`（≥30Hz，带外推时间戳）；3) 启动期在真实
  odom 到位前发布初始位姿（init_x/y/z/yaw 参数，语义同 pose_controller 的 init_state_*）。
- **as2_exec_proxy.py**（ROS2 侧，rclpy）：TCP 收段轨迹 → 组 TimedPath（首段
  send_goal + `is_final=false`，中间段 modify，末段 is_final=true）→
  `/drone0/follow_timed_path`；订阅 `/drone0/sensor_measurements/odom` → JSON 回传
  TCP；编排 Takeoff（至起点高度）→ GoTo（起点上方悬停）→ 等首段轨迹。
- **adapter_navigation.launch**（ROS1 侧顶层 launch，替代上游 navigation.launch 的角色
  而非修改它）：include 上游 `airsim_exploration.launch`（同参数）+ 上游
  airhunt_bridge/sensor_bridge.py 节点（同 upstream navigation.launch 写法）+
  pos_cmd_relay 节点；**不启动上游 pose_controller**。上游 navigation.launch 文件
  原样保留在只读树里不再被引用。
- 服务器落位：适配包真目录放 `$WS/src_ext/airhunt_exec_adapter`，软链进
  `/data/wjb/airhunt-ws/src/`（fix1 同款手法，只读树零接触）。

## 5. 语义映射与坐标系

| 上游 | 适配层 | 本仓 |
| --- | --- | --- |
| PositionCommand.trajectory_id 递增（重规划） | 段切换事件 | TimedPath.revision 递增 + modify |
| PositionCommand.trajectory_flag | 段尾标记 | is_final |
| position/velocity/acceleration/yaw | 逐点直转 | TimedTrajectoryPoint 同名字段 |
| header.stamp（绝对） | 换算 | time_from_start = stamp − 段起点 stamp |
| /simulator/odom = ENU world（上游约定） | relay 直接发布 AS2 ENU odom | sensor_measurements/odom（ENU）恒等映射，仅换 frame_id/时间戳 |

坐标系对齐是零变换的：上游 ROS world 是 ENU（run-launch.py 启动器已把 AirSim NED
转成 ROS ENU），AS2 odom 也是 ENU——relay 不做轴变换，sensor_bridge 内部既有的
ENU→NED 逻辑继续生效。**前提**：两边世界原点一致（同一场景同一 episode 起点，
由编排脚本保证）。

## 6. 风险与对策

1. **首点连续性校验**（follow_path_extended.cpp goal 校验）：上游 traj_server 用
   /odom_world 时间前推出首点，天然接近真实位姿；若校验拒绝，proxy 丢弃首点前
   预置当前真实位姿点（时间=now+0.1s）。M2 实测。
2. **PX4 编排**：CabinLake 场景为 ComputerVision（无物理），AS2 若接 PX4 需独立
   PX4 SITL 实例（不连 AirSim，UDP 直连 AS2 platform）——FlowPilot 栈已验证
   「AirSim 渲染 + PX4 动力学真值」分工。M2 首选此形态；若需要更轻的第一步，
   允许临时用 AS2 无 PX4 平台跑 M1（仅验证通道与上游兼容性，不作为验收形态）。
3. **双栈相机冲突**：AS2 侧 sensor 栈（uav_as2_sensor_adapter）与上游 sensor_bridge
   都会连 AirSim。适配形态下 AirSim 只服务上游渲染；AS2 侧只订阅 odom/控制，
   不启用其 AirSim 相机采集（编排时不开对应 sensor 进程）。
4. **时间同步**：TCP 两端主机时钟相同（同一 4090），JSON 行带单调序号防乱序；
   relay 回流 odom 用 rclpy 时间打戳，ROS1 侧换 rospy.Time.now()。
5. **pos_cmd 频率**：上游 traj_server 采样率（>50Hz）高于 TimedPath 需要密度，
   proxy 每 0.1s 取一个采样点组段即可（TimedPath 语义是离散时间点列）。

## 7. 里程碑

- **M1 适配壳跑通（ROS1 内）**：relay 发布初始/替身 odom → 上游 FSM 全链不崩、
  轨迹段完整采集、JSON 流可读（不上 AS2）。判据：exploration_node FSM 事件链与
  基线轮一致，relay 日志段数=上游 PLAN_TRAJ 次数。
- **M2 AS2 接入**：proxy 组段下发 follow_timed_path，真实 odom 回流；AirSim 渲染
  对齐真值（final-camera 与位姿一致）。判据：无瞬移渲染跳变，FSM FINISH，
  completed=true，路径长≈真实飞行路径长。
- **M3 全链闭环验收**：episode 6 官方判据全过（run-launch.py 语义不变），落点距
  人工标注 <2.5m（基线轮 1.77m 为参照）；契约 README 验收表 K1 行更新为
  「适配层完成（执行链=AS2+PX4 真实动力学）」。

## 8. 零改动清单（实施时逐条自检）

- upstream/ 子模块：无任何文件改动（git status 干净）。
- 上游只读树 /data/wjb/AirHunt：无改动（manifest 反验）。
- 本仓既有代码：仅本目录新增文件 + ws/src 增加软链 + 编排脚本（assets/，树外）。
- 上游 navigation.launch：文件不动；新顶层 launch 不 include 它而 include 其子级
  airsim_exploration.launch 与 sensor_bridge 节点声明（内容照抄自上游 navigation.launch，
  属"新增引用"而非修改）。
