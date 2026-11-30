# Avoid-MPC PC验证入口

2026-11-30：仿真任务姿态/高度预防保护均可选、默认关闭，完整记录暂态与恢复；该默认不作为真机配置。stage3请求4.5m/s一轮完成，5m/s一轮完成（导航含停22.49s、实测速峰4.929m/s、误差0.1209m），独立复验首障碍后掉高碰地，5m/s尚未稳定通过。保持原native/bridge/飞控与0.85/0.85，不增加策略。完整记录见`dev/avoid-mpc/parameter-search-20261130/speed5-summary.md`，原失败和完整矩阵缺口保留。

## 准备与启动

复用主仓共享`.venv`、本机资源配置、已安装Playground场景和固定onboard/flight_board镜像。初始化锁定上游子模块后：

```bash
.venv/bin/python deployment/avoid_mpc/check_baseline.py
.venv/bin/python deployment/avoid_mpc/prepare.py
.venv/bin/python deployment/avoid_mpc/run.py \
  --output log/avoid-mpc/stage3-new --scene staggered-forest \
  --speed 3 --record-depth --hud-port 19920
```

有屏启动需继承本机有效DISPLAY/XAUTHORITY；本机值留在本地环境，不写入共享配置。`prepare.py`校验原版提交、wheel哈希与运行输入，构建native、bridge、执行层和传感器；算力/工作站镜像都须匹配确定性输入摘要。使用宿主共享`.venv`，系统Python3.10缺少宿主入口使用的`hashlib.file_digest`。

运行分四方：可见AirSim、PX4、onboard算法/AS2和独立工作站任务。只挂载生成配置、证据和运动租约，不挂载源码或overlay。任务原生起飞、测量悬停推力、调用NavigateToPose，停止后降落解除武装。仅确认安全收口后清理本轮资源。

## 配置和任务边界

`algorithm.yaml`唯一声明固定任务旋转、原task模式及平台几何。Playground使用`task_frame_yaw=pi/2`、`task_mode=forward`：earth+y映射原算法+x，原零heading在task系表达。原forward固定任务高度，不添加自建高度控制。公开目标限制为task+x轴（横向0.05m容差、x∈(0,500]）；支持UNCONSTRAINED和对应task零航向的TARGET_YAW，拒绝KEEP_YAW。`global_goal`仍为原有分支，但106轮高度失稳，不能当作通过任意目标验证。

`--scene staggered-forest`为独立stage3，起飞槽NED[61,0,0]、目标前进60.5m。`open-field`可作独立平台诊断，不替代stage3。场景只提供终点，不提供路线给算法。请求速度与实测速度分别记录；native/bridge上限10m/s。118/119的2m/s与120/123的3m/s各两轮通过，3m/s导航含停止窗口33.21/34.68s，实测峰值2.982/2.997m/s。历史122/121的3.5/4m/s因0.6rad工程门中止，不能据此推断确定速度上限。3m/s停止时曾越过目标约1.76–2.40m后回稳，最终到点不代表全程未越目标；当前结果不覆盖紧邻障碍的终点。

保留原180sim秒任务时限、0.6m到点、250ms输入、50ms状态配对、100ms求解/控制和1e-3残差门。默认collision_radius/waypoint_clearance均为0.85m，与上游默认0.5/0.2m不同，不能称为原场景同工况。前者进入速度相关软障碍代价，并非硬碰撞包络；后者同时控制首点edge查询和额外重规划轮次。0.85m来自历史接触距离约0.615m加余量，尚无完整碰撞体尺寸验证。

仿真实验允许暂态姿态/高度变化；本入口的任务侧预防保护默认关闭，不作为真机配置。实际碰撞、输入/求解时效、任务超时及到点/物理停止要求继续执行。`--altitude-guard`显式开启旧高度保护（相对起飞完成高度下降>1m或绝对偏差>2m），关闭时仍记录完整高度及恢复情况。真机保护值须在独立部署配置和验证中声明。

任务侧倾角中止保护默认关闭。用`--tilt-guard`显式开启，默认触发值为0.6rad；用`--tilt-guard --tilt-limit-rad 0.8`开启并指定门限。只传`--tilt-limit-rad`不会开启保护。开关同时作用于导航和恢复检查；无论开关状态，实际姿态及原0.6rad超限统计均保留。生成task.json和结果记录开关与门限；这不改变MPC或飞控自身约束。旧证据未含开关字段时，离线分析按当时已启用处理。原中止记录不改判；此前0.8rad专项见`dev/avoid-mpc/parameter-search-20261130/tilt-relaxation-summary.md`。

`--waypoint-clearance 0.2`仅覆盖本轮生成配置，保留collision_radius和默认配置，供参数诊断；它也会改变重规划轮数及后续参考/地图查询，不能把闭环差异只归因于首点改写。117轮使用0.85/0.2、1m/s，约42.39秒在10.59m处导航中碰撞，未恢复绕行，不推荐作为修复配置。证据：`dev/avoid-mpc/geometry-parameters-20261130/result-summary.md`。

`forward`是持续前飞算法，有限目标停止由Bridge负责：进入最终位置容差的一半后取消已有FollowReference，待位置模式、输出静默250ms、状态新鲜、速度<0.3m/s稳定2s且最终位置误差仍≤请求容差才成功；短暂出容差重置位置稳定窗口；原12秒停止总限内物理已停而目标未稳则到点失败并正确确认停止。此处改变任务收口触发顺序，没有给MPC新增减速参考。旧验收“停止前低速稳定”不继承为通过，当前流程单独验证。111未修复版本越过4m目标后接触场地边界的失败保留。112/113交接越界和过早锁失败保留；114最终版开阔4m通过、误差0.278510m，115同版stage3原门180秒树前超时，剩余50.2629m，输入/求解拒绝和控制过期均为0，五类命令映射通过。

`--case short`是当前正常任务入口。其他历史case（lateral/cancel/sensor_loss/algorithm_loss等）尚未按收敛版任务/航向契约完成复验；部分旧恢复/更新请求仍使用已不支持的KEEP_YAW，不能作为当前故障通过入口。完整矩阵保持未完成。

## 证据及审计

当前速度试验保留在`dev/avoid-mpc/parameter-search-20261130/`，矩阵为`dev/avoid-mpc/validation-matrix.md`，过程按用户要求同时索引到`skill/temp/avoid-mpc/README.md`。新采集先用log目录，收尾提取必要证据到dev；这些材料不进入运行依赖。历史增强版结果经本地证据索引查阅，不继承成熟度。迁移交付与未完成项见[验收说明](../../docs/Avoid-MPC复现验收.md)和[TODO](../../src/tool/navigation/planner/avoid_mpc/TODO.md)。

`analyze.py`和`analysis/playground.py`生成状态、速度、时序与求解分支摘要；`audit_bag.py`在真实Humble消息环境离线核验算法→AS2→PX4值映射。AS2平台独立缓存姿态与推力；有界值匹配不证明原子控制对或唯一源身份。`analysis/edge_snapshot.py`只重建单帧图像的edge操作，不证明历史地图/真实场景净空。

大图与控制分进程录包，保留metadata与全部分片。`archive_bags.py`滚动处理已关闭分片，退出后补归档尾片并核对哈希、metadata和topic计数；容器root创建的目录先按权限流程归还宿主所有者。当前`check_window.py`仍只识别历史AirSimNH标题，Playground窗口检查须按实际窗口身份选取，不能据旧脚本失败称场景无屏。

109仅移除逐地图查询线程创建，相同域/淘汰和原模型不变；六项回归通过，完整180秒无控制过期，仍在约10.3m树前超时。等距候选顺序变化单列为边界。执行日志瞬态未来戳拒收须按原戳检查最终消费，不能由包间隔正常推断时效全部正常。

整体复现仍未完成；算法边界、当前失败和外部归因证据均以[收敛基线](../../docs/Avoid-MPC收敛基线.md)为准。
