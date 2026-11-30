# EVA Tracker 迁移技能候选

本页汇总各轮留存的 EVA 候选回写记录。校验文件中的 `cur-skill/` 指原工作区的正式目录，补丁与哈希均沿用当时的路径和基线。 证据后附原工作区路径时，该文件随原项目留存。

正式目录 `cur-skill/` 的 68 个文件在本轮开始和结束时逐字节一致，也逐一对过 EVA 仓库提交 `f17db8a` 中对应的 Skill 文件。本轮仅在 `skill/temp/eva-tracker/` 的[执行诊断候选](uav-validate-pc-runtime/references/execution-diagnostics.md#核对下游是否在采集期间返回)增加在线消费的计时和同输入回放核对方法。[正式目录校验](cur-skill-integrity.json)

本次增加计时方法对应地面实时预测结果（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote-evidence/object-observation-live-mwz352bb/score.json`）和短时遮挡结果（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote-evidence/object-observation-live-mwz352bb-panel/score.json`）。落地话题就绪和地面挡板属于项目改动，见 EVA 接入记录（原工作区 `eva-tracker-delivery/dev/eva-tracker/object-detection.md`）。

本轮向[架构分析候选](uav-analyze-repro-architecture/SKILL.md#inference-依赖与算法归属)写入按下游实际消费字段检查已有 Tool 的方法，向[规划适配候选](uav-adapt-planner/SKILL.md#1-冻结-planner-能力)写入保留失败障碍用例、先验独立能力再回归的方法。项目中的两处弯路与接入情况见 EVA 复盘（原工作区 `eva-tracker-delivery/dev/eva-tracker/object-detection.md`）。

该轮保留了原始快照遮挡对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote-evidence/object-observation-archive/snapshots.jsonl`）和原地图在线量测的 EVA 回放（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote-evidence/object-observation-ground-repeat/object-result.json`）。在独立目录中从五份原件应用候选补丁，逐文件核对生成的正文，并校验原件和候选的十个 SHA-256 值。

五个候选 Skill 直接放在本目录。下表链接到各自实际修改的文件；同一 Skill 的其余配套文件复制自正式版本。跨 Skill 和仓库级引用按原仓库的目录结构解析。哈希清单中的路径以工作区根目录为起点。逐行修改见 [cur-skill.patch](cur-skill.patch)，原件和候选件的 SHA-256 见 [hashes.txt](hashes.txt)。

| 候选文件 | 实际写入内容 | 来源 |
| --- | --- | --- |
| [架构分析](uav-analyze-repro-architecture/SKILL.md) | 将复现记录位置与仓库贡献指导统一到 dev/任务。 | [贡献指导](https://github.com/Air-Suck/aerohub/blob/aa88d45cba0610d1f7051c6ddc5c4aa7da9dd664/docs/%E5%BC%80%E5%8F%91%E8%80%85%E8%B4%A1%E7%8C%AE%E6%8C%87%E5%AF%BC.md) |
| [平台传感器适配](uav-adapt-platform-sensors/references/airsim-px4.md) | 参考项目须配对真实地图、出生点和相机外参；区分地面观察与机载视角，遮挡前验证目标确已入画。 | Elastic 同图实飞清单（原工作区 `elastic-following-design/log/elastic-thirdperson-live-04/runtime.json`）、EVA 机载位姿（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-elastic-01/visibility/placement.json`）和三段检测（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-elastic-01/visibility/result.json`） |
| [ROS 适配](uav-adapt-ros/SKILL.md) | 修正过程记录位置；ROS 1/2 消息对照按观测时间和坐标系判断，分别核对外层和嵌套 Header 的 seq。 | [ROS 1/2 捕获脚本](https://github.com/Air-Suck/aerohub/blob/aa88d45cba0610d1f7051c6ddc5c4aa7da9dd664/src/tool/navigation/planner/eva_tracker/tests/capture_prediction.py) |
| [规划适配](uav-adapt-planner/SKILL.md) | 修正过程记录位置；跨版本数值一致仍须核对交接导数，增加端点和段内解析样本；首版无解时保存真实输入并核查种子路径和参考占据。 | 执行拒绝日志（原工作区 `eva-tracker-delivery/dev/eva-tracker/blocks-03/as2.log`）和解析对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/numeric-final/acceleration.txt`）、同帧无解对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-elastic-05/replay-station.txt`） |
| [PC 执行诊断](uav-validate-pc-runtime/references/execution-diagnostics.md) | 加入同会话断流落地后的两级诊断，区分重复请求和固件预检，并核对地面复位及复飞的物理证据。 | 05 的 AS2 应答（原工作区 `eva-tracker-delivery/dev/eva-tracker/blocks-05/as2.log`）、06 的固件状态（原工作区 `eva-tracker-delivery/dev/eva-tracker/blocks-06/final-status.txt`）和07 的复飞记录（原工作区 `eva-tracker-delivery/dev/eva-tracker/blocks-07/events.jsonl`） |

项目自身的句柄命名、执行轨迹导数、System Tool 幂等处理、仿真启动器和采证修复都记在项目卡点表（原工作区 `eva-tracker-delivery/dev/eva-tracker/matrix.md`）。技能候选只提炼可迁移的诊断方法。本次证据可以检验这些方法在 EVA 的出处；判断它们能否让下一次迁移更快，需要用另一项目独立验证。

本轮在这五个候选文件中继续修改了两份。规划适配加入原函数逐条件计数、按传感器分组重放和无阻挡对照，出处为179 个候选的原生重放（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-elastic-05/station-rejection.json`）。平台传感器适配加入逐帧存档和级联各级实调次数、后端数值对照，出处为在线采集（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-ground-07/visibility/result.json`）与第二级重放（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-ground-07/stationary-models.json`）。节点安装位置与 PowerShell 参数传递的修复保存在项目中。

09 至 13 轮再向上述两份候选回写。规划适配加入未观测格、真实量测射线与独立机体净空的核对方法，见同一失败帧（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-coverage-09/survey-coverage.json`）。平台传感器适配加入默认角色平移核验、运动与遮挡对时以及真值输入的评分边界，见静止对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-motion-10/visibility/result.json`）、继续横移（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-motion-12/ground-prediction-error.json`）和反向留出评分（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-motion-13/ground-prediction-error.json`）。项目中的 TF 采证、PX4 地面启动检查和受控横移夹具见项目专项记录（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson.md`）。

本次补记在规划适配候选中加入参数来源核对。记录上游默认值、本地实参、地图取整后的格数及机体包络来源，用于区分配置影响和算法搜索范围。EVA 的数值与未验证项见项目卡点（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson.md#卡点上游搜索与-airsim-膨胀参数`）。

随后在同一规划适配候选增加分步改变膨胀和分辨率、从原生程序读取半格取整结果、独立检查优化输出净空与进度的方法。第 08 轮对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-map-comparison-08/result.json`）、第 09 轮对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-map-comparison-09/result.json`）。

第 14 轮回写正常入口的首版成功采证，以及按应答、生效、参考、实测和碰撞时间识别正在执行的轨迹版本。0.15 m 一格是本项目设置，保存在项目记录中。实际首版输出（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-one-cell-14/first-solver-output.txt`）、执行事件（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-one-cell-14/events.jsonl`）。

第 14 轮后续归因再加入两项核对。对同一时标的原生轨迹和执行参考量取插值差异，分别检查优化器软限速与执行端实际速度。用米制有限差分核对距离场梯度单位，并记录单变量对照对净空和峰值速度的影响。执行与离线对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-one-cell-14/execution-audit.json`）、梯度差分（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-one-cell-14/esdf-gradient.csv`）。

第 15 轮加入按执行者实际插值检查点间轨迹、静止首版重定时，以及执行保护与绕障任务分别验收的方法。具体静止窗口、限速和机体尺寸保存在项目中。旧碰撞帧与无障碍对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/survey-admission-replay.json`）、在线保护（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson-checked-15/admission-result.json`）。

第 17、18 轮回写软代价与求解器速度的多帧对照、保持地图及执行门槛、原路线在线复验的方法。速度取值对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/static-survey-speed-ab/results.json`）、第 17 轮（原工作区 `eva-tracker-delivery/dev/eva-tracker/fixed-survey-tuned-17/obstacle-result.json`）、第 18 轮（原工作区 `eva-tracker-delivery/dev/eva-tracker/fixed-survey-tuned-18/obstacle-result.json`）。

远端复验实际更新了[平台传感器适配候选](uav-adapt-platform-sensors/references/airsim-px4.md#大图像跨容器传输与状态就绪)。加入部署镜像入口和参数类型核对、PX4 与 RPC 分别就绪、组件早退定位、按同一深度 stamp 串联全链路计时，以及固定输入条件对照并发与复测飞行负载的方法。EVA 的分辨率、线程数、QoS、镜像、录屏和项目代码变更见项目远端记录（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md`）。

随后在同一候选补充 Fast DDS 跨容器 SHM 对照。记录如何保持两组容器布局相同、用实际命名空间和发送字节验证图像路径，并按相同飞行阶段统计最大帧间隔。地面对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote-evidence/transport-ground-comparison.json`）、飞行专项（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md#fast-dds-共享内存对照`）

两次 SHM 绕障首版拒绝的同输入重放，实际更新了[规划适配候选](uav-adapt-planner/SKILL.md#障碍场景第一版无解)。加入同镜像原样重放、原生密采样与执行插值并列几何复核、多传感器相交回波及上游范围核对、只交换一个起始状态字段的诊断方法。EVA 重放和独立几何（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md#shm-首版轨迹拒绝的原始输入重放`）

原版 RViz 仿真离线基线进一步补充了原样回放、区分规划线与实际机体轨迹、按同一占据图复核绕行与接触语义的方法。原版仿真证据（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md#原版-rviz-演示与固定测站的实测对照`）

到位点后移对照实际补入同一规划适配候选。固定世界参考，先用同一份点云比较不同起点，再分别实采以核对输入可见性和首版提交检查。到位点对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md#固定测站到位点后移对照`）

两格膨胀对照继续补入规划适配候选。确认膨胀作用于前端占据查询、优化器仍用原回波，并要求同实参、独立净空和滚动闭环的分段证据。膨胀对照（原工作区 `eva-tracker-delivery/dev/eva-tracker/linux-remote.md#015-m-栅格膨胀两格对照`）

角色观测接入实际补入平台传感器候选。按动作实测时刻分段，先验静止投影与预测，再验采样历史 TF 和空中实际预测。按观测有效性判断缺帧，保留各阶段的实际覆盖证据。机载观测与预测记录（原工作区 `eva-tracker-delivery/dev/eva-tracker/thirdperson.md#场景人物的机载观测和预测`）

## 原路线跟飞与 TrackObject

- [架构分析](uav-analyze-repro-architecture/SKILL.md#分析方法)补充任务、规划和执行的状态所有权，以及 ROS 节点、求解子进程和部署位置的核对方法。
- [ROS 适配](uav-adapt-ros/SKILL.md#共享目标状态适配)补充 `TrackObject` 估计反馈与关联实测的选择，按会话、重捕获世代及源时标维护 Planner 历史。
- [平台传感器适配](uav-adapt-platform-sensors/references/airsim-px4.md#大图像跨容器传输与状态就绪)补充点云等待同刻位姿和重复深度帧诊断。回合与源时标记录（原工作区 `eva-tracker-delivery/skill/temp/eva-tracker/README.md`）
- [规划适配](uav-adapt-planner/SKILL.md#滚动轨迹的导数核对)补充按执行插值计算未来交接 P/V/A，按最新时钟及实际生效回执判断换轨。
- [PC 验收案例](uav-validate-pc-runtime/references/validation-cases.md#机载相机跟飞)补充悬停积累观测、运动门、独立计时和任务终态。TrackObject 原路线验收（原工作区 `eva-tracker-delivery/dev/eva-tracker/evidence/trackobject-follow-20261128/follow-result.json`）
- [PC 执行诊断](uav-validate-pc-runtime/references/execution-diagnostics.md#跟飞录屏出现顿挫)补充用每路源录像帧时标、AS2 参考、实际姿态和轨迹生效事件复核明显顿挫。EVA 机载实际约 4.8 fps，合成 10 fps，复核的 26 次交接中相邻位置参考最大相差 3.9 cm。这些数值随该轮证据保存。轨迹事件（原工作区 `eva-tracker-delivery/dev/eva-tracker/evidence/trackobject-follow-20261128/events.jsonl`）
