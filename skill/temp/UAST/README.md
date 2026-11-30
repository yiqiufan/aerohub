# UAST 接入中的 Skill 更新

本页保留 UAST 的候选技能与各轮复盘。测试分支里的文件链接固定到已核查的提交。 证据后附原工作区路径时，该文件随原项目留存。

System Tool 起降交接复用了 `uav-validate-pc-runtime` 的执行诊断方法。分别核对 FollowTimedPath 终态、停止服务回执、控制器模式和实测速率，再关联 System Tool 降落结果与 PX4 的落地、上锁状态。本轮交接时仍观察到 1.57 和 0.74 米/秒的速度，两组均完成受控降落。[交接与飞控记录](https://github.com/Air-Suck/aerohub/blob/8e3b08c4874bea7b0aacbc0e1e6d72570af1dd9d/src/tool/navigation/planner/uast/validation/system-tool-sitl.json)

延长方块闭环测试时，让方块、机载相机和飞控从同一个开始消息读取结束时刻。判定主动找回时，记录机载相机与固定在失跟位置的对照相机各自首次重见的时刻，再单独核对恢复同向跟随的时间窗口及是否再次失跟。本轮机载相机比对照相机早 28.09 秒重见方块，随后恢复过跟随，也出现了第二次失跟。50 秒录像与判据（原工作区 `uast-delivery/dev/uast/evidence/marker-50s/README.md`）

UAST 航向接入独立的 AS2 更新接口后，按相同方块路段对齐策略分档、AS2 实际发布的位姿参考和 PX4 机头，并用飞控 ULog 核对最终输入。在本轮速度控制模式下 `trajectory_setpoint.yaw` 为空，实际使用 `yawspeed`。运动窗口的观测新鲜度与结束后由动作持有的固定航向需要分别核对。本轮首弯末端的策略到参考角差减小，但 20 秒找回仍未通过。同一首弯的两版实测（原工作区 `uast-delivery/dev/uast/evidence/marker-live-yaw-120/README.md`）

改变仿真方块速度后，按相同路段的起止位置比较相机转角，并记录首次失跟时方块走过的路程。两组都跑 20 秒时，较慢的方块在同一时刻还没走到同一位置。本次降速后首次失跟推迟了 4.13 秒，但方块只多走了约 0.49 米。降速对照与路线对齐（原工作区 `uast-delivery/dev/uast/evidence/marker-live-sitl-120/README.md`）

候选技能补充了仿真真值掩膜的来源检查和逐像素回归，适合在架构分析确认观测来源后、CUDA 权重移植前使用。可从现有 `uav-prepare-cuda-inference` 的模型数值对照流程进入。[候选 Skill](uav-verify-simulator-mask-parity/SKILL.md)

UAST 的配置声明掩膜高 24、宽 40。上游实际按 OpenCV 目标尺寸 (24, 40) 缩放，得到 40 行、24 列，再将同一块像素内存重排为 24 行、40 列。首次实现按常见宽高顺序缩放，张量形状正确，固定样本却有 32/960 个像素不同。保留上游排列后，可见、全遮挡和出画三组的深度及掩膜均逐元素一致。该顺序仅属于锁定的 UAST 版本。 差分测试（原工作区 `uast-delivery/deployment/airsim/demos/uast/compare_reference.py`） · 固定帧结果（原工作区 `uast-delivery/dev/uast/evidence/parity.json`）

已有的 ROS 2 节点边界技能用于区分模型输入、原版状态机、客户端和执行权限。UAST 算法本身的跟踪状态与已弃用的 Tracking Tool 是两件事；本次运行入口只调用 UAST 仿真组件。 过程记录（原工作区 `uast-delivery/dev/uast/README.md`）

这次把实测过的 Object Detection 配对步骤补入同一技能：检查后端公开的类别、同步 RGB-D、判断实例位置是否有效，以及用空画面检查陈旧结果。部署中的 YOLO 对咖啡杯返回 `UNSUPPORTED_QUERY`，对公交车能同时给出掩膜和三维位置。首次 3D 请求可因深度订阅刚建立而只得到二维结果。[固定台架入口](https://github.com/Air-Suck/aerohub/blob/8e3b08c4874bea7b0aacbc0e1e6d72570af1dd9d/deployment/airsim/demos/uast/run_snapshot_fixture.sh)

闭环验收补充了 `uav-adapt-planner` 中的时间交接检查。对每个真正执行的 revision，核对“参考点绝对到达时刻 = 原始观测采集时刻 + 预测时长”。即使所有 revision 都有接受和生效回执，仍要用飞控位置单独检验进度和间距。本例保持相同路线、速度与通过标准，修正时间对齐前后，20 秒位移进度分别为 60% 和 80%。实测与原始反馈（原工作区 `uast-delivery/dev/uast/evidence/rail-sitl/README.md`）

在独立 Blocks 实例中临时卸载原有角色后，重新加载原地图可以恢复角色及其原始行为。验收时既查角色名称和测试方块是否清除，也等过地图原有的起步延迟，记录角色自己产生的位移。本例只观察最初 15 秒时角色仍站在出生点，延长观察后测得位移 0.236 米。场景恢复与两组实时验收（原工作区 `uast-delivery/dev/uast/evidence/marker-live-sitl/README.md`）
