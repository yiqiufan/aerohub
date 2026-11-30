# Native 感知消费时间实验

`map_manager/`、`onboard_detector/` 是从锁定 NavRL 选取 C++ 算法和必要接口建立的
项目维护实现，原文件哈希见各包 provenance.json，保留 LICENSE.upstream 与源码声明。
未复制训练、模型权重或 Python YOLO 执行器。参考 upstream 不修改。

## 已实现的实验边界

- depth+pose/odom 同步回调检查尺寸/编码/存储布局、有限位姿、单位四元数、固定世界系、
  采样时间新鲜度和同步偏差；重复或倒序图像不覆盖新数据。
- `common/source_consumption.hpp` 区分 pending、processing、completed，只有算法完成
  才推进 revision。checked查询同时检查ROS时间和墙钟完成年龄，时钟冻结不能延长有效期。
- 地图完成占据更新及膨胀后才标记消费完成；传感器、更新和查询使用同一串行回调组，
  避免接收与更新并发覆盖源头信息。此候选仅启用深度路径，点云回调暂不消费。
- 检测、跟踪、分类在每张新图像上顺序执行一次，不再三个timer反复处理缓存。
  速度的帧间隔改用实际源时间差；Kalman当前步长采用本次源间隔。
  分类需要足够历史时checked服务保持未就绪；首帧不做零间隔速度估算。
- 无输入时不运行依赖未初始化几何的地图可视化/聚类或检测UV图发布。

## 查询契约

- `map_manager/srv/RayCastStamped`：`occupancy_map/raycast_stamped`，返回两组原始
  sensor/state Header、completed revision、成功/错误、射线端点及每射线 observed 标记。
  当前只接受 NavRL 的4m、10°、4线、[-10°,20°]固定profile。
- `onboard_detector/srv/GetDynamicObstaclesStamped`：
  `onboard_detector/get_dynamic_obstacles_stamped`，返回相同消费元数据与障碍列表。
- Header中的sensor frame仍为真实相机系，不能直接把它作为Inference的world-frame Header；
  Tool必须基于已完成的地图投影/检测世界坐标及必要TF定义编码观测的世界系，并保留采样时间。
- 服务success表示该算法快照已消费且新鲜，不证明所有空间已观测、障碍为空或导航安全。
  最大量程与未知空间必须分开；`observed=false`不得包装成已知空闲。
  observed仅为额外覆盖诊断，不是上游NavRL输入门槛；补充origin_known、
  first_unknown_distance和known_samples，避免起点未知遮蔽后续已知区间。
- 旧不带时间服务保留作对照，不用于后续正式导航消费。

## 尚未接通、不能据此裁剪验收的部分

- 原地图的动态障碍清理存在无总截止等待。本实验关闭该调用，保守保留地图占据，
  尚未完成与 stamped detector 的动态清理协同；不是完整NavRL地图迁移成功。
- 官方辅助YOLO person识别仍需统一Inference接入；本实验无对应模型进程。不能把空话题
  当辅助分支已验证，原检测消息缓存的时效也仍需明确。
- 深度有效像素、畸变、姿态来源、标定/杆臂和真实AirSim采样必须另行验证。
  当前Header检查不能代替这些物理条件。
- 非均匀历史/目标重关联下速度估计仍需真实运动数值对照；单次合成平面不证明跟踪精度。
- 时钟重置与状态历史重置尚无显式服务，倒序源暂时拒绝，运行恢复策略仍待实现。
- 不接导航Action、模型执行或Behavior，不宣称已形成飞行能力。

## 开发复验

```bash
bash src/tool/navigation/planner/navrl/tools/verify_perception.sh
```

固定onboard v0.1.2中从native源码编译地图、检测和安全速度消费者，使用组件独立overlay，
不替换共享镜像。注入640x480、16UC1的合成深度平面与位姿，验证无输入未就绪、
完成版本/真实源时间对应、重复帧和冻结失效；不是实际仿真传感器或飞行验收。

## 0/144 定位结论（已解除误判的接入阻碍）

真实节点诊断显示：原点未知，144条射线首个未知距离都为0；继续扫描发现18条射线
含已知栅格。投影平面x=2.400000095m，与2m轴向深度+0.4m相机前移一致；
前向水平射线命中x=2.2m（经过地图膨胀），后向无命中返回4m。
stamped与legacy端点逐项相同。投影、castRay和原始查询函数与锁定上游源码完全相同，
但该检查不声称完整地图生命周期都等价。

实际C++ DDA迭代器从障碍端点向机体回溯时，不返回终点所在机体体素；轴向用例
访问24个体素、包含相邻体素、不包含机体体素。结合map.raycastUpdate向body位置
回溯的源码，这解释了机体起点为何可能仍未知，不能简单归因为相机覆盖不足。

上游castRay从一个地图步长开始，ignoreUnknown=true；本项目新增检查却要求起点
已知并要求整段已知。二者不是同一完成标准。修复的是诊断表达和Agent的准入判断：
保留未知信息，不填自由体素、不改射线、不因0/144要求更换传感器。完整已知射线数
不作为PPO编码的接收门槛；未知空间的实际飞行风险仍须独立评估和验证。

系统时钟、冻结ROS /clock、重复帧和新鲜度测试仍通过。新增回归检查投影位置、
前向命中、后向量程、legacy一致性与起点/后续已知区间。原启动崩溃历史仍保留。

## 下游真实推理消费实验

设置NAVRL_SENSOR_CHAIN=1运行ROS推理验证入口，可将本测试实际地图端点/检测列表
编码后调用GPU。源sensor时间保留；世界坐标Header依据已经执行的深度投影/检测
坐标变换填写，不把原光学坐标直接改名。测试姿态/速度为静止合成fixture，
不能据此声称已适配真实Odometry的速度表达或状态估计。
组合链路通过且冻结ROS时钟后推理拒绝重用；没有运动消费者。

## 完成通知与跨感知输入组装（2026-11-27 候选）

地图的 `completed_history_size=8` 模式保存完成更新/膨胀后的不可变局部栅格，支持
`occupancy_map/raycast_history` 按真实 observation_stamp 查询。当前 native 另支持独立
LiDAR 点云地图输入；上文深度路径描述是早期实验边界，不代表当前仅能消费深度。

地图快照和检测历史入队后，分别发布 `occupancy_map/completed_epoch` 和
`onboard_detector/completed_epoch`，类型为 `onboard_detector/msg/CompletedEpoch`，
包含原始 sensor/state Header 与 revision。通知仅证明对应结果已完成并进入有限历史，
不保证消费者请求时尚未淘汰、未过期或查询位置仍在局部栅格覆盖内；消息到达时间不作观测时间。
地图历史关闭时不发布地图完成通知。检测仍须达到原分类预热帧数才能发布可查询完成结果。

history-enabled Navigation adapter 在本地有限完成元数据中选择最新可配对组，再选择
同一50ms联合时间窗中的真实 pose/twist。地图与检测的 exact-source 请求在同一冻结
实测位置并行发出，返回的两个Header和revision须逐一匹配。无完整组时只等待完成通知与
实测状态，不靠raw image header推测检测完成，不反复以RPC搜索历史。查询位置、原始
源时间、200ms状态/300ms感知门限和计算后复核保持不变；淘汰和迟到结果不降级为latest。

`test_completed_inputs.py` 负责安装后adapter的完成时间线与异常测试；
`test_calculation_pair.py` 验证真实DDS并行派发、截止和迟到清理；
`test_map_history.py` 和 `test_perception_consumption.py` 检查原生完成事件与可查询
结果的Header/revision一致性。合成输入测试不代替真实柱林闭环或动态障碍精度验收。
