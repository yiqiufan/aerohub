# NavRL 导航计算与 Tool 接线

`python/navrl_cycle.py` 管理单个异步计算，`python/navrl_services.py` 调用共享
InferNavrl 与 GetSafeActionChecked；它们不自行授予运动权限。独立
[`uav_navrl_tool`](../../bridge/navigation.py) 实现现有 NavigateToPose / UpdateNavigationTarget，
由工作站任务调用，速度执行交给 FollowReference 速度插件及共享执行权限节点。

## 输入与计算

- 保留官方 check_obstacle 分支：首末水平四分区、竖向索引1:及动态编码非零。
  无障碍直接朝目标计算，其他情况调用真实 CUDA PPO；两条分支都经过 checked 安全服务。
- 固定目标水平轴；输入为真实位置/世界速度、36×4射线和最多5个动态障碍。
  body twist 按原采样时间 TF 旋转，不使用真值或服务返回时刻替换源时间。
- 地图使用真实完成源戳，检测器保留8个完成快照供精确epoch查询；缺失或陈旧拒绝。
  Tool先按整个同步窗口与时效筛选实测位姿/速度组合，再选最新合法组合；
  不以“最近于源+固定偏移”代替准入检查。位置改变后重查射线，地图与检测源epoch一致。
  RayCast.start_angle为弧度，分辨率与FOV为度。
- 检查frame、源时效、skew、ROS倒退/冻结、墙钟计算期限、完整模型版本、CUDA设备、
  请求ID及三组返回源Header。迟到结果、旧目标revision/session/generation均不可执行。
- 当前计算墙钟预算0.15s，state源年龄0.2s、环境0.3s、计算skew0.08s；
  Tool配对要求更严格的0.05s，配对墙钟预算0.12s。任务速度上限1m/s，当前飞行矩阵0.5m/s。
  不通过重戳、重复旧结果或放宽期限维持运动。

## 生命周期与执行

公开接口支持COMPLETE、UNCONSTRAINED/KEEP_YAW，当前保持起始yaw；其他要求明确拒绝。
一次只接受一个目标。更新撤销旧计算并确认旧Behavior停车，再开启新session；尚不支持不停顿交接。
每条VelocityFrame绑定真实session/token/revision、递增序号和最早观测时间。
到点、取消、超时和服务异常均撤销计算，并等待Behavior保持模式及实测低速持续确认。
Action终态不替代停车证明；停车不确认则阻止后续任务。外层不重复获取authority持有的MotionLease。
顶层协程消费计算异常，避免异常穿透rclpy Task导致executor退出。

## 验证与边界

```bash
src/basic_function/inference/models/navrl/.venv/bin/python \
  src/tool/navigation/planner/navrl/tools/test_navigation_cycle.py
NAVRL_SENSOR_CHAIN=1 bash src/tool/navigation/planner/navrl/tools/verify_ros_inference.sh
```

12项生命周期注入测试、16组官方分支AST对照、实际native/ROS/HTTP/CUDA合成深度消费链，
以及6类DDS失败/迟到探针均通过；这些证据不等于飞行通过。
公开Action/AS2/真实authority已有地面夹具测试。实际有屏AirSim/PX4已跑通3m官方直行分支、
停止与Land/disarm；独立5.5m策略接近实验通过一次（71次CUDA输出、误差0.396m），
旧第二轮在直行阶段流过期失败保留。2026-11-26定位并修复时间配对错误，
相同150/300/200ms门限下，两轮策略接近、正常、断流与取消共五轮复验通过。
原8m任务仍失败保留，其目标距实测占据点0.184m；更复杂场景未验收。
最新修复的重复飞行、取消与断流结论按[预声明矩阵](../../../../../../../../deployment/airsim/demos/navrl/validation.md)分别记录。
当前GPU为宿主专用worker，ROS计算在自包含候选镜像；尚非完整GPU容器交付或整体复现成功。

实际执行速度上限来自已确认的 Behavior session。FollowReference Goal 的轴上限为 float32，
NavigateToPose 的请求为 float64；例如 .65 在会话中为 .6499999761581421。
计算与安全服务共同使用原请求和会话三个轴上限的最小值，非法会话上限拒绝；
不使用放宽执行门限或对安全返回值再次限幅来兼容。真实ROS序列化回归见
`tools/test_session_speed.py`，覆盖 .5/.65/.8/1.0 和无效、不对称轴上限。

25ms计算周期包含配对、查询、推理与安全工作，完成后只等待剩余周期；
超出周期时至少让出executor 1ms，不突发追赶。该调度不刷新任何源时间或扩展有效期，
完整飞行可用性仍以部署验收为准。

### 可选的静态有限响应约束

`safe_action_node.static_response_time` 默认为 `0.0`，保持原有求解。显式启用正值时，针对每个真实静态返回点加入有限速度响应模型的制动半空间，与原 ORCA 平面、速度球一起求解并检查。当前间距已经小于 `robot_radius + safety_distance` 时仍拒绝；不调整几何尺寸、不忽略返回点，也不在求解后缩放输出。

模型使用 `v_dot=(u-v)/tau`，法向朝向远离表面方向，`gap=distance-clearance`，要求 `n·u >= max(0,-n·v)-gap/tau`。这是依赖平台响应假设的附加约束，不提供任意控制器上的制动保证；动态障碍仍采用现有 ORCA 处理。默认不启用。NavRL 高速柱林实验通过 `NAVRL_STATIC_RESPONSE_TIME` 显式传入，并在起飞前查询实际节点参数确认生效。平台变化需要重新测量和验证，不能直接套用某次响应拟合。

`tests/response_plane_test.cpp` 保留有限响应下“零速度参考仍可能越过间距”的动力学反例；该模型回归不替代实际 AirSim/PX4 验收。

### 相同完整输入的确定性推理复用

`navrl_navigation.exact_inference_cache_enabled` 默认关闭。开启后，只有同一执行代际、相同 frame 与三个原始源时间、四个完整 float32 输入张量都相等，才复用已成功且及时返回的 MEAN actor 原始输出。缓存有界为一项；换任务、撤销或时钟回退时清空。每轮仍执行全部时间检查和安全服务，不缓存安全速度或执行命令。`navrl/calculation.inference_cache_hit` 标明复用，`inference_requests` 只统计实际发出的推理请求。平台或模型不具备确定性推理语义时不可启用。

静态有限响应约束启用时，原静态球 ORCA 的切锥分支可能与制动半空间矛盾。原解无法认证时，native 允许为相同静态球改选零构造参考下的 cutoff 分离平面，再重新求解并逐平面认证。构造参考只选择静态速度障碍的支撑分支；实际测量速度仍用于响应约束，动态障碍、盒体支撑、高度及速度球不变。两个分支均无法认证仍拒绝，绝不返回 LP4 松弛后的违规结果。这不是已标定的飞行器制动保证。

历史完成帧调度为状态的200ms有效期预留50ms计算余量（两个25ms周期）：开始query前要求测量状态年龄不超过125ms（另预留25ms查询），query返回后不超过150ms，否则在原120ms配对窗口内等待真实新完成帧并重新查询。余量不保证计算必然按时；原cycle最终200ms检查和Behavior原300ms观测检查始终保留。不能通过重标时间或用新状态替换旧位置上的几何实现这一调度。

锁定 AS2 的 `publishTwist()` 为同一个状态样本发布本机 `base_link` 速度和相同 stamp 的
`earth` 姿态；该分支必须按原 stamp 配对，速度使用该权威姿态旋转到 earth，保留
原测量时间及原始消息。其他 frame 仍需原时刻 TF；不得以最新 TF、近邻姿态或错
stamp 的姿态替代。该规则依赖实际 AS2 发布实现，换状态提供者必须重新核对。

`static_response_trajectory` 默认 `false`。显式启用且 `static_response_time>0` 时，先求解不含新增响应半空间、但保留现有 ORCA、障碍几何、高度和速度约束的候选；按相同的一阶响应时间，检查每个真实静态回波在 `time_horizon` 内的连续轨迹间距。检查使用速度范数上界给出区间距离下界，递归细分，不能认证的区间拒绝；不是仅检查离散采样点。认证失败仍使用原响应半空间 LP；最终数值修正后的速度再次认证。该模式用于减少径向半空间对绕行的保守性，不恢复上游全部语义，不处理未观测障碍，也不提供未标定真实动力学的保证。实验入口为 `NAVRL_STATIC_RESPONSE_TRAJECTORY=1`，需包含该参数的新镜像；不得用旧镜像的验收结论继承通过。2026-11-28 stage3 候选验证状态见 Demo validation。


2026-11-29：本文件中的响应保护性能结果属于历史实验模式。新源码通过
`safety_profile`显式隔离实验；默认恢复上游preferred velocity构造ORCA，
响应模型关闭。本机几何仍为变体，完整边界、运行参数及验证限制见
[SAFETY_SEMANTICS.md](SAFETY_SEMANTICS.md)。新默认尚未飞行验收。
