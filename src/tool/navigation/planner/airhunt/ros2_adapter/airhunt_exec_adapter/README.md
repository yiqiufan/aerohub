# airhunt_exec_adapter — AirHunt 执行链适配层（M1 + M2）

> 设计文档：[../DESIGN.md](<../DESIGN.md>)（架构/映射/风险/里程碑）。
> 本包是**纯新增**适配层：不 import、不修改上游 AirHunt 任何文件；仓库化部署后
> 运行源为 catalog 仓库树本目录（服务器 ws/src 软链直指仓库树；早期
> `$WS/src_ext/airhunt_exec_adapter` 落位方式已退役，历史见 skill/temp PROCESS.md）。

## M1 范围（本包当前内容）

**做什么**：接管上游 `pose_controller` 的对外接口并采集轨迹段。

- `scripts/pos_cmd_relay.py`：订 `/planning/pos_cmd`（PositionCommand）→
  按其语义向 `/simulator/odom` 发 Odometry（100Hz 最新命令重发、姿态=加速度+yaw
  构造、stamp=命令 stamp——逐条复刻 pose_controller.cpp 数学）；同时按
  `trajectory_id` 切段缓冲，段闭合后整段 JSON 行发 TCP 127.0.0.1:28502。
- `launch/adapter_navigation.launch`：新顶层 launch。节点声明逐字照抄上游
  `configs/navigation.launch`（include 上游 airsim_exploration.launch +
  sensor_bridge 节点），**唯一差异=不启动 pose_controller，启动本包 relay**。
  上游 launch 文件原样保留在只读树，不再被引用。
  适配层 arg：`tcp_host`(127.0.0.1)/`tcp_port`(28502)/`self_test`(false)，
  M2 新增 `odom_feed`(**默认 false，保 M1 兼容**)/`world_origin_z`(0.0)/
  `world_yaw_offset`(0.0)。
- `package.xml` / `CMakeLists.txt`：catkin 包骨架（rospy 脚本包）。

**M1 不做（已由 M2 补齐，见下节）**：AS2 对接、PX4、真实动力学、TCP 对端
`as2_exec_proxy.py`。M1 阶段飞机仍是“命令即位姿”的替身行为（与上游等价），
但对外接口已换手、轨迹段已可采集。

## 服务器部署（4090，/data/wjb）

```bash
# 1) 包真目录落 src_ext（目录从 catalog 仓库上传），软链进 ws
cp -r <上传目录>/airhunt_exec_adapter /data/wjb/airhunt-ws/src_ext/
ln -sfn /data/wjb/airhunt-ws/src_ext/airhunt_exec_adapter /data/wjb/airhunt-ws/src/airhunt_exec_adapter
chmod +x /data/wjb/airhunt-ws/src_ext/airhunt_exec_adapter/scripts/pos_cmd_relay.py

# 2) 重建（咒语环境）
E=/data/wjb/airhunt-runtime/.runtime
export PATH="$E/bin:$PATH"; source "$E/setup.bash"
cd /data/wjb/airhunt-ws && catkin build airhunt_exec_adapter
source /data/wjb/airhunt-ws/devel/setup.bash   # 或沿用 run-launch 的 source 链

# 3) 只读树反验（部署不触碰上游）
# git status 在 git archive 纯净树上必然 fatal（无 .git），不可用；
# 唯一正确方法 = sha256 清单：
cd /data/wjb/AirHunt && sha256sum -c /data/wjb/airhunt-assets/source-manifest.txt   # 220/220 OK
```

## M1 验证流程

**A. 冒烟自测（不起场景，秒级）**

```bash
roslaunch airhunt_exec_adapter adapter_navigation.launch self_test:=true
# 另终端发一条命令（位置任意）：
rostopic pub -1 /planning/pos_cmd quadrotor_msgs/PositionCommand \
  "{header: {stamp: now}, position: {x: 1, y: 2, z: 1}, yaw: 0.0, trajectory_id: 1}"
```

判据：`/simulator/odom` 出流（100Hz）；relay 日志 `first position_cmd received`
与 `segment closed seq=1`；`[loopback] segment` 回环日志出现；Ctrl-C 后
`relay summary: segments=1`。

**B. 全链 episode6（与基线轮同口径）**

照旧起场景+感知栈（run-launch 编排不变），仅把 roslaunch 目标从
`navigation.launch` 换成（init 用 episode6 值，同基线轮传参）：

```bash
roslaunch airhunt_exec_adapter adapter_navigation.launch \
  init_x:=-151.857 init_y:=186.916 init_z:=-3.0 init_yaw:=<基线值>
```

### M1 验收判据

| 判据 | 看哪里 |
| --- | --- |
| episode 跑满不崩 | run-launch 监督循环无 "process has died" |
| completed=true | result.json（recording 判据不变） |
| FSM 事件链与基线一致 | SPIN→PUB_TRAJ→EXEC_TRAJ→…→FINISH 序列对齐 |
| 段数==重规划数 | relay `segment closed` 条数 == FSM PLAN_TRAJ 次数 |
| 段轨迹合理 | TCP/回环 JSON：点数≥2、dt 单调、段间 t 连续、P/V/A 数值范围正常 |
| 渲染正常 | final-camera.png 有画面（sensor_bridge 照常工作） |

**episode6 实测（2026-11-28，outputs/navigation-20261128-020751，全绿）**：
completed=true、43.56s（基线 43.19s）、落点距标注 1.296m（基线 1.775m）；
FSM SPIN→PUB_TRAJ×8→FINISH，PUB_TRAJ 与 relay traj_id=1..8 一一对齐；
relay 共捕 9 段（id 0→8 单调，dur=points×0.01s 精确，含 traj_server 预热 id=0 200 点段）；
final-camera.png 红白伞近景入画。注意：episode 轮 relay `tcp_sent=0/connected=False`
属预期（无 28502 消费者，断线丢段带计数 tcp_dropped=9）——M2 的 as2_exec_proxy
必须先于 relay 就绪，否则段全丢。

### 回滚

把 roslaunch 目标换回上游 `navigation.launch` 即恢复原链，本包零残留
（src_ext 目录与软链可留，不参与构建即不影响）。

## M2 实现（as2_exec_proxy.py，ROS2 侧对端）

### 拓扑与职责

- **relay（ROS1）**：订 `/planning/pos_cmd` 采集段 → TCP 28502 上行；同时把
  AS2 回流真值（经参数换算到 planner 世界系）发上 `/simulator/odom` 顶替命令
  回显——上游 FSM/sensor_bridge/perception **零改动**，CabinLake 相机自动跟着
  真实飞行投影。
- **proxy（ROS2 Humble）**：TCP 28502 服务端；收段→重定基→TimedPath→
  `/drone0/follow_timed_path`（goal/modify/stop）；起飞前 hold 真值；编排
  arm→offboard→takeoff→settle→派发→land→disarm 全流程；status JSON 落盘。

### v2 线协议（TCP 28502，proxy=服务端，JSON 行）

1. **hello 握手**（每连接第一行）：relay→proxy
   `{"type":"hello","role":"segments","v":2}` 与
   `{"type":"hello","role":"odom","v":2}`；proxy 按 role 分流，unknown 关闭。
2. **段行**（relay→proxy）：段对象
   `{type:"trajectory_segment", seq, trajectory_id, t_start, t_end, n_points,
   complete, live, points:[…]}`；点对象 `{dt, p:[3], v:[3], a:[3], yaw, yaw_dot,
   flag}`；dt=秒（相对段首），t_start/t_end=ROS1 墙钟秒。`live:true` 为段内
   增量快照（`live_period` 默认 0.5s 节流），`live:false` 为段闭合终版；
   `complete`=末点 flag==TRAJECTORY_STATUS_COMPLETED。
3. **odom 行**（proxy→relay）：
   `{"type":"odom","stamp":<float 秒>,"p":[x,y,z],"q":[w,x,y,z],"v":[x,y,z]}`
   ——**drone0/odom 原始局部 ENU 值**，proxy 不做任何 world 换算。

### origin 与坐标语义

- 局部→世界换算全在 relay 参数侧：`p_world = p_local + (init_x, init_y,
  world_origin_z)`，`q_world = quat_from_yaw(world_yaw_offset) ⊗ q_local`。
  默认 `world_origin_z=0`、`world_yaw_offset=0`（planner 世界系=ENU 化 NED，
  与 PX4 局部 ENU 轴向平行，仅平移 spawn origin，M2 设计已证）。
- proxy 的 `init_x/init_y` 须与 launch 同值（同一起飞点）：仅用于①起飞高度
  独立自举（`takeoff_height` 默认 3.0——首段是地面旋转段，首点 z≈0 不能当
  起飞高度）②首段一致性核对（段首点 xy 距 origin >2m 告警）。proxy 的
  `world_z_offset` 在 z 轴另加一次平移（默认 0）。

### 放行门控（FSM INIT 死锁规避）

- FSM INIT→SPIN 只等 `/simulator/odom` 到来。M2 形态：**proxy 起飞完成**
  （takeoff_result 成功、进 SETTLE）才开始回流真值；relay 端 odom_feed 已连接
  但真值未到 → **不发布也不回显**（hold）→ FSM 停在 INIT 等第一帧空中真值，
  从悬停位起 SPIN/PLAN，首段连续性 0.15m 天然满足。
- 已知限制：放行后 relay 恒用最后一帧 real（无新鲜度检查）——proxy 断流时
  保持旧真值，由 `mission_timeout`（默认 300s）兑底。

### proxy 语义映射与派发规则

- trajectory_id→revision 全局递增（首 goal=1；validate 拒 revision==0 且须
  严格递增）；末点 flag==COMPLETED→is_final；frame_id=`<vehicle>/odom`
  （fixed vehicle-local ENU，绝不用移动 TF）。
- 重定基：valid_from=now+LEAD(0.05s)；段点平移 −(age+LEAD)，dt=0 前插精确
  插值点（首点连续性比对 AS2 实际位姿，0.15m）。
- 段内 live 快照→modify（`MIN_MODIFY_GAP` 0.4s 节流；窗口天然满足）；
  **跨段（新 trajectory_id）→stop(Trigger)→等应答→新 goal**（modify 的 start
  窗口硬结论：新 start 必须落在旧路径覆盖窗内）。
- 非 final 段提前终止（如 TRAJECTORY_EXPIRED）→清态自动重派；follow goal
  连续被拒 ≥10 次→fail；`mission_timeout` 默认 300s。
- **Land 失败绝不在空中解除武装**（照抄本仓 mission.py 纪律）；正常落地后才
  disarm→释放 offboard（诊断性）。

### proxy 参数（ROS2）

`vehicle`(drone0)/`tcp_host`(0.0.0.0)/`tcp_port`(28502)/`init_x`/`init_y`/
`world_z_offset`(0.0)/`max_speed`(2.0)/`takeoff_height`(3.0)/`takeoff_speed`(0.5)/
`land_speed`(0.5)/`settle_s`(3.0)/`mission_timeout`(300)/`status_file`
(/tmp/airhunt-m2/proxy-status.json)/`odom_send_period`(0.02)；use_sim_time 强制
False（全链墙钟：relay 墙钟、proxy 墙钟、AS2 栈墙钟、PX4+AirSimNH 实时≈墙钟）。
ROS2 依赖：`uav_planner_interfaces`（本仓 FlowPilot overlay 已构建）、`as2_msgs`。

### M2 用法

```bash
# ROS2 侧（必须先于 relay 就绪，否则段全丢）：
python3 as2_exec_proxy.py --ros-args -r __node:=airhunt_as2_exec_proxy \
  -p init_x:=<同launch> -p init_y:=<同launch> -p tcp_port:=28502
# ROS1 侧（M2 全链）：
roslaunch airhunt_exec_adapter adapter_navigation.launch \
  odom_feed:=true tcp_host:=<proxy可达IP> init_x:=… init_y:=… init_z:=… init_yaw:=…
```

proxy 运行位（FlowPilot compute 容器内 vs 宿主 Humble+DDS 跨界）待服务器网络
侦察后定。

### M1 兼容（字节级）

- `self_test:=true`：hello/live 帧/odom_feed 全关（回环判据与 M1 冒烟一致）。
- launch 层 `odom_feed` 默认 false：M1 冒烟/episode 轮零行为变化；
  odom_feed=false 时 relay 走 M1 命令回显分支（与 v1 语义一致）。
- `as2_exec_proxy` 的 `/clock` 订阅与 `sim_clock` 硬门（v3-clock 补丁线
  `55739bcb`）：`LEAD=0.2`、`GEN_SAFETY=0.1`、`CLOCK_FRESH_S=2.0`；
  build_path 前 `as2_clock_ready` 硬门；若 ROS1 侧 seg_wall 早于 sim_wall
  不止 2.0 s，status.json 的 `sim_clock_present=false` 且 verify 全 FAIL。
- 仓库化部署（2026-11-28）：运行时从 catalog 仓库树读 adapter/launch/
  场景/入口；服务器 ws 软链重指仓库树；`src_ext/airhunt_bridge` 退役；
  服务器路径 `/data/wjb/aerohub-pc-skill-rule-catalog/`。
