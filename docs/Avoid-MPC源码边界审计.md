> 历史审计：本文描述收敛前的增强实现及越界原因，不代表当前源码。当前差异以[源码基线](Avoid-MPC收敛基线.md)为准；增强代码已从活动实现移除，历史证据保留。

# Avoid-MPC 源码边界审计

日期：2026-11-29。范围：锁定上游与当前 worktree native 的关键决策链静态核查；没有新增试飞，没有回滚实现。本报告不是完整逐行等价证明。

## 结论

已经越过“原算法必要迁移”的边界。当前实现是 Avoid-MPC 数学核心、改动后的地图查询域、自建局部引导与恢复、主动观察和可选倾角约束组成的实验系统。上游目录保持干净不代表 native 忠实。近期 stage3 通过记录属于这个系统，不能归因为原方法，也不能用当前 5m/s 失败估计上游速度上限。

上游：`src/tool/navigation/planner/avoid_mpc/upstream`，提交 `04717780ba6f2a0d5f4daaec4d75290e29d627a8`；本轮 `git status --short` 为空。以下 U 指该目录下 `roswrapper/ros/src/avoid_mpc/`；N 指同组件的 `ros2_adapter/native/`。表中均为实际源码核查，不由新增文件名推断。

## 对照与处置建议

| 项目 | 上游依据与行为 | 当前 native 依据与行为 | 判定及建议 |
| --- | --- | --- | --- |
| 首点边缘避障 | U `src/AvoidanceStateMachine.cpp::PlanWapionts`：只查首点，不安全时取最近一个 edge 替换首点，无 edge 则刹车 | N `include/avoid_mpc/planner.hpp::step` 仍保留此分支；但先调用 EdgeGuide 改写目标 | 原首点机制有保留，不能因此声称整条导航等价 |
| 额外导航策略 | 上述原决策路径没有当前这些 fallback | N `edge_guide.hpp`：侧向多扇区多候选、approach/pass 状态、目标保持；再调 `certified_route.hpp` 网格寻路、`certified_advance.hpp` 前探、直线后退和 `retreat_trail.hpp` 轨迹记忆 | 明确算法扩展，偏移最大；应从忠实基线移出，保留为独立实验成果。继续加无进展记忆的方向暂停 |
| 全局到点与参考 | U `GetInitPath` 已支持 `global_goal`，但尾点速度仍写成 x 方向 mSpeed；`GetRefStates` 无条件前推 terminal x 且清 terminal y | N `planner.hpp` 沿局部目标生成三维速度参考，近目标减速；terminal 朝目标延伸；guide 活跃时反复重建预测 | 修正真实存在的任务适用问题，但改变优化输入，不能称纯坐标迁移。应明确记录为目标语义改动并做固定输入差异对照；上游并非完全没有 global_goal |
| MPC 数学与预算 | U `tools/mpc_obstacle_casadi.py`、`HighLvlMpc.cpp`、`config/mpc_parameters.yaml` | N `tools/model.py` 默认无倾角版；30 步、dt .033、3近邻、3次外循环，Ipopt tol 1e-4 / max_iter 10，node 默认权重/gain/tau/控制界与该上游配置对应 | 保留较多原核心；`tests/model_check.py` 只比较10组固定随机输入的目标、约束及目标梯度，未比较完整感知—参考—求解—闭环。数学局部对照不能背书全算法等价 |
| 倾角包络及初始化 | U 对应控制上下界没有新增 tilt cone | N `tools/model.py` 可追加倾角约束；`tools/generate.py` 另生成 .48rad 模型；`src/solver.cpp` 对该模型额外使用悬停 rollout 初值 | 明确优化问题和数值初始化扩展。CLI 默认关闭，但102–104使用开启版本，必须随结果标注；不能笼统说模型保持上游 |
| 占据查询域 | U `FrameKDMap.cpp::QueryNearest`：当前视锥内且点数够时占据/edge 均可直接用当前帧；否则查候选关键帧 | N 同函数仅 edge 保留当前帧优先；占据使用历史查询域，`GetNearestDistance` 亦纳入保留占据 | 有安全动机，仍改变 MPC 接收的障碍，属于几何语义变更，不能与纯 KD 加速混称等价优化 |
| 历史淘汰与静态假设 | U `FrameKDMap.cpp::Update`：超容量或不满足 DroneBehindPts 时移除旧帧 | N `src/node.cpp` 显式置 `retainOccupiedBehind=true`；`FrameKDMap.cpp` 改淘汰条件并将被移除帧点加入 `occupied_history.hpp` 的历史结构 | 实际运行开启，不能因 MapConfig 默认 false 就说未生效。改变记忆范围及障碍寿命，静态场景假设需显式声明；原方法基线应分开 |
| 自由空间证据 | U 对应地图/首点决策没有当前完整自由球覆盖接口 | N `FrameKDMap.cpp::IsObservedFree*` 独立自由观测历史、整球证明及 .3m cube 联合覆盖；恢复路径按完整机体证据准入 | 新环境表示和路径准入策略；保守不等于等价，应随恢复扩展单列 |
| 主动偏航 | U `PubCmd` 的 yaw 固定0 | N `observation_yaw.hpp` 与 `src/node.cpp` 在 free-yaw 下按目标转向、holding 扫描，并限速/限偏差 | 改变相机观测及下一轮地图，属于主动感知策略扩展；free-yaw 接口允许此行为，但不说明行为来自上游 |
| 求解接纳与恢复 | U `HighLvlMpc.cpp::Solve` 提取返回解并 warm start；未见当前状态/残差准入门 | N `src/solver.cpp` 检查状态、有限值和残差1e-3；`planner.hpp::retrySolver` 对特定迭代拒绝保留 guide、重建预测 | 准入门可作为平台安全机制保留并声明更严格；拒绝后的 guide 保留是自建恢复语义，不能算上游逻辑。两侧 warm start 均存在，不能将其误列为新算法 |
| 平台与执行 | U ROS1/原控制发布、状态外推 | N Humble、深度标定/时间坐标、状态同步、AS2/PX4 推力映射和会话时效门 | 必要适配可保留；改变动力学和调度仍需独立验证，不能仅据源码判等价。此项未完成全量控制响应审计 |
| 索引和观测优化 | 既定查询域内的最近邻计算 | N 精确坐标距离缓存、联合占据索引、KD叶大小、分段计时、指令审计 | 可保留为工程成果；等价只相对于修改后的同一地图/查询域，不能消除上述地图域偏移。调度与立即dispatch需另查因果/时效，不能自动列为数学等价 |

## 已有证据能说明什么

102、103同镜像在请求4m/s的独立Playground stage3通过；104请求5m/s、固定12m前看失败，恢复循环及控制时效问题未解决。三轮均含自建guide、历史地图、free-yaw和0.48rad模型。失败与成功原始证据保持，位置见 `dev/avoid-mpc/evidence/stage3-leaf256-102-104.json` 及各轮证据目录。此处引用既有结果，未重跑。

没有足够证据把性能收益分摊给上游MPC、几何变更、guide、主动偏航或倾角约束。既有模型数值对照、指令映射审计和录包完整性检查解决了各自工程问题，不构成这些策略的消融。即使更早版本未含某些扩展，也需逐轮核对源码/配置，不能事后把早期通过当忠实基线。

## 收敛方向

1. 暂停新增导航/脱困策略。审计当轮保留实验实现和全部证据；后续已按当前基线移除增强代码。
2. 下一开发目标应是 native 内的最小忠实基线：保留必要ROS2/平台适配、安全准入与诊断；恢复上游地图查询/淘汰、首点edge和参考语义；排除自建guide、自由证明恢复、主动扫描及新增倾角约束。继续遵守不修改上游、不fork、不做ROS1运行兼容。
3. 上游 terminal 的 x/y 假设与我们的转向到点任务存在冲突，先对原样行为和明确修正后的目标语义做离线对照，再决定本次到点复现允许的最小差异；不能悄悄将修正后的版本称原样。
4. 先用相同深度/状态序列逐步比较地图近邻、参考参数、求解输出与状态转移，再固定一个速度做原门stage3闭环。原方法是否能通过目前未知；失败可作为复现结果，不通过继续堆策略获得“复现成功”。
5. 当前增强系统另作项目实验方案；如果继续研究，独立做地图、guide、yaw和倾角约束消融。其优劣与原方法忠实复现分别判定。

## 本轮验证与限制

完成关键源路径静态对照、上游工作树洁净核对及文档边界修正；未构建、未试飞、未证明完整求解等价。没有修改算法源码或飞行参数。贡献指导要求的提交/分支同步不在本轮进行，用户未授权commit/push/merge。磁盘本轮约30GB可用，不再将旧满盘状态报告为当前阻塞。
