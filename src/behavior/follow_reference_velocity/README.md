# FollowReference 外部速度执行候选

复用原生 `FollowReferenceBehavior` 宿主与 `FollowReferenceBase` 扩展点，插件类
`follow_reference_plugin_external_velocity::Plugin`，保留 `as2_msgs/action/FollowReference`。
原姿态/角速度插件及消息不变；本包不是导航规划器。

**默认禁止输出；当前有开发仿真闭环证据，尚非稳定交付。** 生产候选通过共享MotionLease、
token及受管控制器入口接入AS2/PX4，原生起降仅在System持有同一journal时放行。
正常3m、运动取消及深度断流已有实际AirSim通过；5.5m真实CUDA策略接近通过一次，
旧第二轮出现过期并停止、降落。后续确认是Navigation状态配对额外等待导致观测超过300ms；
配对修复后同门限连续两轮策略及正常/取消/断流实飞通过。动态场景、长期可靠性和进程崩溃恢复仍有缺口。
路由、启动前提与限制见 [执行权限](AUTHORITY.md)。

## 接口与职责

- `external_velocity/session`：session/revision/token、约束及执行阶段；active=false是流已撤销，
  stopped=true才表示输入状态满足停止确认条件。header保留会话激活时刻，不当周期心跳。
- `external_velocity/control`：固定世界系速度、原计算Header、最老实际观测时间、序号和
  safety_valid。只允许当前会话/版本/token，且模式确认后重新计算的帧。
  生产导航Tool必须先消费native安全速度成功结果，不能将Inference-ready当成安全有效。
- `execution/lease`：ExecutionLease ACQUIRE/RELEASE协议。无服务/未授予token时Goal拒绝；
  插件没有自授权限或绕过开关。
- `execution/lease_state`：外部authority的当前owner/session/token与speed/hold权限，
  检查ROS源时间和wall到达年龄；失联撤销速度，保留未释放状态并拒绝新Goal。
- 当前仅支持FIXED_YAW和同planning_frame的目标，Goal逐轴上限不超过部署速度上限。
  modify拒绝；暂停后须取消旧Action、等待停止确认，再发新Goal。

计算时间Header直接原样进入GuardedReference中的Pose/Twist，不经double秒重建。
Source timestamp精确到纳秒；只有权限节点校验后才发布到accepted控制器入口。
`SpeedMotion`负责显式模式协商，必须再确认ControllerInfo。逐帧参考由Behavior内部在
非阻塞执行门后发布，避免原handler隐式重新协商/等待造成样本过期；Planner不发布参考。
`HoverMotion`用于停止请求，并结合模式与速度确认；拒绝use_actuator_commands旁路。

## 生命周期

纯C++ StreamSession区分IDLE、STARTING、STREAMING、STOPPING、STOPPED。
校验会话、版本、序号、world frame、计算/观测时间、逐轴及范数速度限制；无效帧不续期。
执行插件与权限节点保留有界带戳样本历史：消息先于本地`/clock`到达时先保留，
只选择当前clock下源年龄与wall接收年龄均合法的实际样本。等待不改stamp、不刷新原接收时间，
旧样本失效、持续未来输入、时钟冻结/回退仍按原契约收口。单次计算过期由Tool丢弃并重新取样，
不会为执行门续期；持续过期仍受既有watchdog约束。
启动有截止时间；输入断流、模式丢失、状态过期、时钟冻结/倒退都会撤销流。
取消或Action终态不等于已停止：插件的wall timer继续管理停止交接，确认保持模式且
新鲜低速状态在墙钟及采样时间上持续满足dwell后，才请求释放租约。
丢失权属时QUIET，不由旧owner继续发Hover争抢，也不悄悄释放尚未确认停止的会话。

## 实际验证

```bash
bash src/behavior/follow_reference_velocity/tests/verify.sh       # 纯C++逻辑
bash src/behavior/follow_reference_velocity/tests/verify_as2.sh   # 固定镜像真实AS2宿主/DDS
```

固定onboard v0.1.2 image ID编译安装、pluginlib加载、CTest及真实AS2 Action/DDS通过：
无authority拒绝Goal、默认disabled拒绝、有会话但安全位或token错误无输出、有效SPEED/YAW_ANGLE
参考、源计算戳纳秒原样保留、取消后无继续速度、夹具低速/模式持续确认后释放、断流收口、
authority心跳丢失静默且阻止新Goal。原生共享镜像不替换。
参数年龄/速度/dwell是当前地面实验profile，不是已冻结飞行配置；有限轮次已有20–25Hz计算及约50Hz执行参考证据，未覆盖长期吞吐或全场景可靠性。

## 仍待完成的关键边界

1. 已实现速度通道authority、token模式代理和参考校验；仍须将原生起降/FollowPath/
   其他FollowReference共同接入受管拓扑，隔离所有控制旁路。**局部通道通过不等于
   全系统仲裁已实现**；仅监视其他Action状态不能替代此项。
2. 已验证无人接收授予的到期回收和迟到模式响应拦截；authority重启保留共享sticky记录。
   崩溃后的物理停止、应急接管与人工恢复仍待验证，不能宣称可自动恢复。
3. Goal与导航Tool接线，实际传感器/推理/安全速度结果、坐标TF、反馈与目标完成。
4. 真实控制器/平台验证stop模式、非恒等坐标、速度闭环及异常恢复；夹具速度不是真机测速。
5. 无源挂载自包含构建、AirSim + PX4 SITL有屏飞行及全部预声明验收。

测试失败清理会先取消Goal再销毁宿主；早期在active Goal下强行退出曾触发原生Action
清理异常，原始日志保留，未将该框架异常宣称已修复或用正常退出替代崩溃恢复验收。

真实authority集成在固定镜像连续四次通过：共享System运动锁互斥、确认停止后交接、
sticky记录阻止重授予、竞争/未注册owner拒绝、错token及旧token参考/模式拦截、
迟到模式响应收口、无人接收授予回收。实际控制器和状态为夹具；未验证真实制动。
模式协商曾阻塞同组platform/twist反馈导致0.212s年龄超限，现使用独立反馈回调组
及互斥保护，保持0.2s门限。测试正向交接允许2s内仅重试BUSY_OR_NOT_STOPPED；
共享journal阻塞和身份错误仍立即失败，不改变实际停止或新鲜度门槛。

诊断撤销日志显式区分计算年龄、源观测年龄、墙钟到达间隔、模式反馈与模式丢失，
并打印同一ROS时钟下的年龄；日志前缀墙钟不能直接与仿真源时间相减。保护门限未改变。
