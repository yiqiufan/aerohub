# NavRL 导航迁移

本轮已按用户确认完成 Playground 原始 stage3、**2 m/s 指令上限**的迁移验收。
59.921m 净前进耗时40.120s，净前向均速1.494m/s，末端误差0.171m。
实现为 **NavRL 策略 + AeroHub native 安全扩展**；完整占据体积约束改变了安全可行集，
不能声称上游数值等价。正式结论、改编边界和分级 TODO 见
[验收与待办](../../../../../docs/navrl/验收与待办.md)。

当前验收拓扑使用宿主 CUDA worker；验收诊断镜像含临时平台时间戳修复，
正式 Fork 来源及干净重建仍待完成。原始失败、未执行矩阵和后续赛道不继承通过。

## 来源与所有权

`upstream/`为官方Zhefan-Xu/NavRL只读参考子模块，提交
`3725bcc2e7c1be4ecf1455d922299ae85042603a`。本项目以
`ros2_adapter/native/`为迁移实现标准，可以修复、重构、剥离；不修改upstream。
MIT来源与各native包的provenance/许可证分别保留，训练第三方依赖另行核查。

```bash
git submodule update --init src/tool/navigation/planner/navrl/upstream
python3 src/tool/navigation/planner/navrl/tools/verify_source.py
```

[source.json](source.json)锁定关键源码及权重。三个官方checkpoint内容相同，SHA256：
`51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3`。
源码校验不等于模型或导航验收；模型来源记录以source.json实际完整哈希为准。

## 核查到的真实契约

| 项目 | 锁定源码中的行为 | 依据 |
| --- | --- | --- |
| 输出 | Beta actor 产生三维归一化动作；经速度缩放、目标参考轴变换后得到世界速度 | `ros2/navigation_runner/scripts/ppo.py`、`navigation.py:get_action` |
| 自身状态 | 8 维：目标方向单位向量 3、水平距离 1、高度差 1、目标参考轴中的世界速度 3 | `navigation.py:get_action` |
| 静态输入 | `(1,1,36,4)`，射线距离先裁到 4m，再以 `4-range` 表示；水平 10°、垂直 -10° 至 20° | `scripts/cfg/drone.yaml`、`get_raycast`、`get_action` |
| 环境来源 | 通过地图服务查询射线端点；不是直接将原始 LiDAR 点云 reshape 成网络输入 | `get_raycast`、`ros2/map_manager/` |
| 动态输入 | `(1,1,5,10)`；含相对方向、水平/高度距离、障碍物世界速度的目标轴变换及离散尺寸编码 | `get_dynamic_obstacles`、`get_action` |
| 参考轴 | 水平参考方向来自收到目标时的位置至目标的向量；原实现后续不随位置重算该轴 | `goal_callback`、`get_action` |
| 无障碍分支 | `check_obstacle` 判定无障碍时绕过网络，直接沿当前位置到目标方向给定速度 | `check_obstacle`、`get_action` |
| 后处理 | 可调用 ORCA 型安全速度服务；ROS 2 服务缺失时直接返回原策略速度 | `get_safe_action`、`include/navigation_runner/safeAction.cpp` |
| 更新 | 三个采集/控制 timer 配置为 0.05s；实际频率及同步性未验证 | `navigation.py:run` |
| UAV 差异 | ROS 1 将目标高度置为起飞高度；ROS 2 将目标高度置为当前高度，且 `height_control=False` | 各版本 `navigation.py` |
| ROS 2 到点 | 距离 ≤1m 时速度清零，未提供 AeroHub Action 完成/停止确认 | `control_callback` |
| 依赖 | 官方部署要求 Torch 2.0.1；TensorDict/TorchRL 从仓内第三方源码安装，两者 version.txt 均为 0.4.0 | `isaac-training/setup_deployment.sh` |

ROS 2 示例为 Go2，输出水平机体轴速度和 yaw 角速度，默认垂直速度为零。
其 `safe_action_param.yaml` 高度包络为 0.7–1.3m，不能直接搬入无人机场景。
地图和检测配置中的相机内参、外参、尺寸及话题同样为示例设备配置。
动态障碍输入缺失与传感器确认无障碍必须区分；不能用全零占位宣称完成动态避障接入。

## 实际接入

- [共享Inference模型](../../../../basic_function/inference/models/navrl/README.md)：独立uv锁定
  Torch2.3.1+cu118、TensorDict/TorchRL0.4；RTX4090真实推理及三组官方加载器数值对照通过。
  ROS InferNavrl→公共HTTP worker保留源Header、严格模型身份与CUDA设备检查。
- [native感知](ros2_adapter/native/PERCEPTION.md)：真实DepthPlanar→地图与动态检测；
  完成源时间、精确检测epoch查询、过期/缺失拒绝。当前候选以完成通知先组装输入，
  再并行查询选定地图/检测版本；该输入链已通过stage2终点至柱林终点62m的
  .5/.65/.8/1.0m/s及1.0复跑五轮闭环。该组显式使用真实LiDAR地图，
  不代表DepthPlanar单源链或其他场景自动通过。
- [计算与公开Tool](ros2_adapter/native/navigation_runner/NAVIGATION.md)：NavigateToPose及
  UpdateNavigationTarget，支持COMPLETE与UNCONSTRAINED/KEEP_YAW；到点、取消、失败等待真实停止。
- [速度Behavior](../../../../behavior/follow_reference_velocity/README.md)：复用原生FollowReference宿主，
  authority复用共享MotionLease，token/模式/源年龄/序号门后才转发给控制器accepted入口。
  原生起降仅在System持有同一共享journal时走受管入口；可信ROS域，不等于DDS安全认证。
- [native安全服务](ros2_adapter/native/navigation_runner/README.md)：强制速度、预测高度与障碍约束，
  checked拒绝不能回退原策略。聚类代理误报已完成 native 修正、失败输入回放与本轮实飞复验；
  有限射线及匀速证书不等于完整连续环境或真实无人机安全保证。

## 开发仿真入口

固定基础onboard_computer:v0.1.2，image ID
`sha256:abd544418551ff53623d58122150ff2e28b50fc9b51a7e22da7e4cce7d9bf49e`。
镜像revision标签unknown，不由标签推导AS2源码版本。使用flight_board:v0.1.2及资源表airsim_nh。

```bash
docker build --network none --pull=false \
  -f deployment/airsim/demos/navrl/Dockerfile -t aerohub/navrl:pc-candidate .
.venv/bin/python deployment/airsim/demos/navrl/run.py --case normal
```

运行前准备模型环境、场景及显示；宿主DDS接收缓冲要求见
[DDS配置](../../../../../deployment/airsim/config/dds/README.md)。runner显式检查，不修改全局配置。
当前开发拓扑为无源码挂载ROS候选镜像＋宿主专用CUDA worker；标准Docker GPU/CDI不可用，
独立worker镜像已通过无挂载CPU严格加载，但未通过容器CUDA验收，不能据开发闭环宣称完整镜像交付。
每轮保留输入哈希、镜像ID、任务/状态/计算/真值日志；新轮额外审计实际mount及资源清理。

## 验证范围与当前限制

当前范围、版本和指标以[正式验收记录](../../../../../docs/navrl/验收与待办.md)及
[仿真验证表](../../../../../deployment/airsim/demos/navrl/validation.md)为准。
普通 `pc-candidate` 构建入口是开发入口，不能替代已验收镜像。
[固定验收入口](../../../../../deployment/airsim/demos/navrl/README.md)显式锁定实际镜像及输入配置。

历史短程、提速和故障实验保留在本机 `dev/navrl/`，旧文档已归档到
`dev/navrl/closeout/history/`。正式经验进入相关 Skill，不以过程记录作为运行依赖。
[输入及执行对照](execution-contract.md)保留源码语义分析。
