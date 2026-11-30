> 本文保存上游源码分析及迁移阶段记录；阶段中的“未实现/待验证”不作为当前状态。
> 当前接口、实际闭环结果及未完成项以 [组件README](README.md) 和 [仿真矩阵](../../../../../deployment/airsim/demos/navrl/validation.md) 为准。

# NavRL 输入与执行接入契约（调查结论）

本文件针对锁定 NavRL `3725bcc2e7c1be4ecf1455d922299ae85042603a` 和
AS2 `2336545fd04821ab3208ad7b2e394a8aeddd91c5`。下述源码事实已核查；
接入要求尚未完成实现与运行验证，不代表 Preprocess 已退出。

## 速度执行端

NavRL 的策略输出是世界系三维速度，默认 ROS 部署逐分量 action_limit 为 1m/s；提速实验可显式选择上游训练尺度 2m/s，并由 worker、ROS Function 和导航客户端核对同一模型尺度身份；不含未来时间点。
沿现有 FollowReference 扩展实现外部速度流是当前候选方向，不对速度积分后冒充上游轨迹。
算法与安全速度处理留在 Navigation Tool；Behavior 管理控制会话和运动执行。

| 已核查接口 | 能力与限制 |
| --- | --- |
| AS2 `as2_msgs/action/FollowReference.action` | 目标点、yaw 和三轴最大速度；最大速度字段是约束，不是策略速度样本 |
| `FollowReferenceBase` | 提供 activate/modify/run/pause/resume/deactivate/end 扩展点；接收目标前检查 FLYING 与 localization_flag，但后者不能证明状态仍新鲜 |
| `SpeedMotion::sendSpeedCommandWithYawAngle` | 可使用带时间的 PoseStamped/TwistStamped 发出速度与航向；标量重载会使用当前时间，不能用它掩盖旧计算结果 |
| `SpeedMotion::sendSpeedCommandWithYawSpeed` | 可发速度与 yaw rate；其坐标系和 yaw 语义需与 Tool 契约一致 |
| 项目 `src/behavior/follow_reference/` | 已有角速度/姿态插件、会话和 StreamGate；消息没有速度字段，不能直接发布 NavRL 输出复用 |

源码依据：AS2 `as2_motion_reference_handlers/src/speed_motion.cpp`、
`as2_behaviors/as2_behaviors_motion/follow_reference_behavior/include/follow_reference_behavior/follow_reference_base.hpp`，
以及本项目 [FollowReference 扩展](../../../../behavior/follow_reference/README.md)。
当前 worktree 的 AS2 尚未初始化；此次读取主工作区同版本子模块，仅作源码核查。

速度流扩展至少需要：

- 每次接管分配会话与 revision，严格递增 sequence；修改、暂停、恢复和取消使旧样本失效。
- 输入携带实际观测与计算时间、坐标系、速度和 yaw；拒绝非有限、越界、未来、乱序、过期及不匹配会话的帧。
- 无效帧不刷新有效期。除 ROS 时间外监测墙钟，防止仿真时间冻结时继续执行旧控制。
- 验证平台与控制器的 SPEED/yaw 模式反馈和状态新鲜度；模式请求发出不能当作已接管。
- 失去输入、推理超时、状态过期、取消和暂停进入可确认的保持；未确认停车不得报告任务成功。
- 与原生起降、FollowPath、其他 FollowReference 实例互斥；单个 Action 的活动状态不提供跨进程仲裁。
- 保留原位置/轨迹及角速度/姿态执行能力。消息或 ABI 变化时重编全部受影响消费者。

后续已实现独立速度插件、VelocityFrame/VelocitySession和真实权限节点；详见文末更新。
这些是本项目扩展，不代表未经扩展的原生Behavior完整支持。

## 地图与动态障碍输入

源码依据为 NavRL `ros2/map_manager/include/map_manager/occupancyMap.{h,cpp}`、
`ros2/onboard_detector/include/onboard_detector/dynamicDetector.cpp`、对应 srv 和
`ros2/navigation_runner/scripts/navigation.py`。

| 源码事实 | 接入影响 |
| --- | --- |
| `getRayCastSrv` 调用 `castRay(..., true)` | 忽略未知栅格；只检查膨胀占据 |
| 射线未命中返回 `start + range * direction` | 最大量程不证明该方向已经观测为空闲；须独立验证地图输入就绪与覆盖 |
| `castRay` 从一个体素步长开始，循环 `i < ceil(range/map_resolution)` | 起点和末端范围的离散语义需在障碍回放中验证，不能假定连续几何碰撞检测 |
| RayCast/GetDynamicObstacles 响应没有源时间 | 新响应不证明地图或检测新鲜；不能用服务响应时间替代采样时间 |
| depthPose/depthOdom 回调存储图像与位姿，32FC1 转 16UC1 | 需核对深度类型、depthScale、相机内外参和同步窗口；输入刷新监测要覆盖实际消费 |
| 动态障碍按水平距离排序，返回 z 速度固定为零 | 最多五个障碍的编码需保持排序；不能声称支持任意三维动态障碍速度 |
| 动态检测使用 wall timer 和配置 dt 推算速度，而非源图像采样间隔 | 需验证重复图像、输入降频、仿真暂停和实际采样间隔；不能把配置 30Hz 当观测 30Hz |
| `cleanDynamicObstacles` 每次等 1ms，while 循环没有总截止时间 | 服务已就绪后失去响应仍可能阻塞地图更新；客户端总截止时间与故障注入必须验证 |

地图/检测数据由感知组件维护，Tool 读取其状态；Inference worker 只执行张量推理。
无数据、超时、地图未就绪和检测确认为空必须区分，不能统一编码成零障碍。
若现有接口无法证明更新被算法消费，需通过本项目适配层或符合 Fork 规则的上游扩展补足；
仅旁听输入话题不足以证明地图已经完成更新。

## 上游部署闭包

`onboard_detector` 另有 `yolo_detector.py`、权重与 person 分类分支；动态检测 C++
订阅二维检测，将其用于动态物体识别。是否运行该分支须在输入契约中说明；保留时模型
同样归统一 Inference，不把 Torch/CUDA 装进 ROS 环境，不擅自以其他 YOLO 模型替换。
仅凭几何动态检测可运行不能声称已覆盖官方人类检测辅助路径。

`navigation_runner/CMakeLists.txt` 构建 SHARED `navigation_runner_lib` 并供
safe_action_node 链接，但没有对应库安装规则；Python 安装项也未覆盖完整模型脚本。
真实原始构建已确认 `install(PROGRAMS)` 目录错误；地图与检测两个包构建通过。
项目自有 [安全速度构建适配层](ros2_adapter/native/navigation_runner/README.md) 已直接编译
原始源码并安装库与节点，动态库解析通过。最终运行入口仍需完整打包，
验证不依赖 build tree；不能以开发 overlay 可启动证明自包含交付。

## 安全速度真实服务诊断

固定 onboard v0.1.2 中运行安装后的服务，以空障碍输入执行三个请求：
正常 `(0.2,0.1,0)` 原样返回；max_velocity=1 时请求 `(3,0,0)` 仍原样返回；
高度1.2m、min/max=0.7/1.3m、horizon=2s时请求 `(0,0,1)` 仍原样返回。
服务代码仅在障碍触发 needSolve 时进入线性规划，高度平面本身不触发求解。
这验证了原实现不能单独保证最大速度及高度包络，不能解释为飞行安全检查通过。
复验脚本为 [check_safe_action_baseline.py](tools/check_safe_action_baseline.py)。

项目接入层必须先验证输入，再对返回值执行有限值、速度与高度可行性检查；失败时进入
明确的停止/保持路径。门限由UAV执行契约配置，不能直接采用Go2示例值。
动态障碍分支中局部 `inVO` 和成员 `useSafetyInStatic_` 存在未明确初始化的源码风险，
这是原参考源码风险；本次按用户授权在项目native实现中修复，上游只读参考不变。

## 尚待冻结与验证

UAV 高度责任、传感器安装与范围、源时间传播、地图更新完成状态、服务截止时间、
速度流消息、资源仲裁以及测试数值门槛均待定案。原 ROS2 示例会固定目标高度并关闭高度控制，
不能直接作为无人机三维导航实现。

运行前冻结适用矩阵与门槛；依次验证真实 checkpoint/GPU、服务与输入失效、Behavior
生命周期/模式/互斥、真实仿真传感器下游消费和有屏 AirSim + PX4 SITL 闭环。
合成张量对照只支持模型适配结论。

## Native 实验更新（后续于上述上游诊断）

用户明确授权项目维护 native，不改只读 upstream；上文涉及“必须Fork”的候选处理
不适用于本次native修复。安全速度已迁移为本地实现，补齐速度/预测高度半空间、
初始化、静态包围盒和非法输入检查。五个真实ROS约束用例与六类拒绝检查通过；
参见 native README。静态/动态避障本身仍待验证，不能沿用旧诊断解释为修复后已安全。
正式导航接口仍需显式状态与失败保持，当前兼容服务的NaN拒绝标记不得进入运动执行。

## 观测与推理接口实验更新

编码器已用12组固定数据与官方观测构造AST前缀对照，不导入原ROS控制节点。
InferNavrl携带三组源Header，实际ROS/HTTP/CUDA合成请求通过；这些Header需由
后续地图/检测接入证明对应真实消费，当前不能自动从服务响应时间赋值。
本轮没有解决上文的地图更新完成/新鲜度与未知空间问题，不改变Preprocess未完成状态。

## 覆盖诊断的准入误判纠正

完整已知覆盖不是锁定上游的策略输入条件。0/144来自额外诊断的起点未知短路；
逐格诊断、真实投影/射线和DDA迭代器回归已定位，不能据此强加360°LiDAR前置条件。
当前保留诊断信息并继续遵循上游射线编码语义，详细数值与验证范围见native/PERCEPTION。
本结论未解决未知空间的飞行风险、传感器实物语义或所有地图生命周期对照。

## 速度执行与权限实验更新

[速度Behavior](../../../../behavior/follow_reference_velocity/README.md) 已在固定onboard镜像
编译、原生宿主加载，并完成真实Action/DDS接口和四次真实权限节点集成。
[权限节点](../../../../behavior/follow_reference_velocity/AUTHORITY.md) 复用现有System
MotionLease，token绑定模式端点，逐帧校验原子参考后才发布accepted入口。
竞争owner、旧token、迟到模式响应、断流、停止交接及sticky记录拒绝均有地面证据。
当前状态和控制器为夹具；真实运动锁目录共享、所有控制器旁路隔离、原生起降/路径
共同接入，以及真实物理停止仍未完成。不能将局部速度通道测试提升为全系统互斥通过。

下一步复用现有NavigateToPose/UpdateNavigationTarget公开接口，将native已消费感知、
真实GPU推理和GetSafeActionChecked串联到VelocityFrame。每个异步结果必须绑定
目标revision、执行session/token和实际源时间；取消后或目标更新前的迟到结果不得发布。
模型ready和推理成功均不等于安全速度有效，也不等于已获得执行权。

## 静态策略尺度实验参数（2026-11-26，尚未完成验收）

`policy_static_clearance`单位米，默认0保持锁定上游编码，合法范围`[0,4)`。
实验vehicle profile显式.45，对应本机.75m与训练.3m碰撞半径差。
只将有限命中射线的距离扣除该值后下限裁0；4m无命中包括float32末位误差不收缩。
这是沿射线的近似，不是精确体积膨胀，不承诺覆盖所有静态几何。
原Snapshot、144条物理端点及送入checked safety的几何保持不变；
安全仍使用本机.75m半径+.3m余量，源/状态/命令时效约束保持。
模型权重、世界/目标坐标变换与公共目标不变，不输入赛道参考点。

该候选单障碍通过，但交错缺口在第二挡板前被命令150ms过期保护停止，
未验证是否改善第二挡板往返，亦未通过该候选完整故障门，不能据此宣称复现成功。
详见部署validation中的按候选结果；反事实CUDA重放只支持诊断。


## 当前安全几何认证边界（2026-11-30 真实输入取证）

`GetSafeActionChecked.success` / `VelocityFrame.safety_valid` 表示当前 native 安全求解
接受了该请求中的几何与速度；请求的静态几何来自144条射线的有限命中点。
它不能证明完整占据地图、未知空间或连续物理表面均满足机体净空。
策略输入与安全求解输入目前共享这些射线，但这不使两者的认证责任相同。

stage3 的2m/s保存请求在同一完成地图epoch、同一查询位置回放时，出现射线最近
距离1.10m、最近占据体素AABB距离不足1.05m的情况；旧完整跟踪轮9次接受，新
执行数值修正轮5次接受已进入占据体积余量。体素AABB是地图表示而非物理真值，
因此既不能将最终拒绝直接判为误拒，也不能把未触发仿真碰撞当作完整净空认证。
证据与可重放脚本位于 `dev/navrl/evidence/boundary-closed-loop/`。

本轮仅修正Behavior对合法速度球边界的浮点误拒，不修改模型144维射线语义、
native避障算法、机体尺寸、安全余量、执行时限或失效保护。1.5m/s单轮完整通过，
2m/s仍在约10m处静态净空拒绝；整体复现未完成，旧候选通过不继承。


最新同版本1.75m/s单轮航段原门通过：36.544s、前向均速1.64157m/s、末端误差.10796m，
1456条精确速度零超限；2m/s仍10.087m静态净空拒绝。完整占据体素审计又发现1.75m/s
成功轮记录区域17次接受未满足1.05m占据体积余量（最小.994m，射线1.10m）。
因此无碰撞完成不等价于全几何认证；先修native安全几何覆盖，不能以更高速度成功
或减少余量替代。完整结论见dev/navrl/evidence/boundary-closed-loop/execution-norm-conclusion.md。
