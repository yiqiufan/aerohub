# NavRL policy worker（适配候选）

模型服务复用公共 Inference runtime、`cuda` 引擎及 `TorchBackend`，每进程加载一个模型。
网络直接引用 `src/tool/navigation/planner/navrl/upstream/ros2/navigation_runner/scripts/ppo.py`，
不复制训练代码，不导入会启动订阅或控制的 ROS Node。算法、地图查询、安全速度和导航生命周期
归 Navigation Tool；此 worker 只执行确定性的 PPO mean 推理。

当前已通过 CPU 严格加载及 RTX 4090 上三组固定张量的官方加载函数数值对照，
公共 HTTP 与非法输入拒绝通过；已增加 ROS Function 候选与真实 DDS/HTTP/CUDA 验证，仍无自包含部署，未登记为公共可选模型。
运行证据与限制见组件的 [README](../../../../tool/navigation/planner/navrl/README.md)。

## 前置与准备

需要初始化 NavRL 子模块、Python 3.10、uv。CUDA 运行需要可用 NVIDIA 驱动和 GPU；
不向根 `.venv` 安装模型依赖。源码提交、权重及 SHA-256 校验由 Planner 的 source.json 管理。
权重直接使用锁定子模块自带的 `ros2/navigation_runner/scripts/ckpts/navrl_checkpoint.pt`，
不重新下载或复制 checkpoint。准备入口先校验源码，再同步本模型锁文件：

```bash
bash src/basic_function/inference/models/navrl/setup.sh
bash src/basic_function/inference/models/navrl/setup.sh --check-cuda
```

默认验证 CPU 严格加载与预热；`--check-cuda` 要求真实 CUDA，并执行官方加载函数与共享引擎
输出对照、非法输入拒绝和公共 HTTP 调用。合成输入的模型对照不代表真实传感器或飞行验收。

环境候选锁定 Torch 2.3.1+cu118、TensorDict/TorchRL 0.4.0、NumPy 1.26.4；完整依赖见
pyproject.toml 和 uv.lock。Torch 与固定版本的 NVIDIA CUDA 运行库统一从 PyTorch 官方 cu118
索引获取，避免 PyPI 大包下载缓慢；全部 wheel 由锁文件校验。上游部署脚本指定 Torch 2.0.1，
但仓内 TorchRL setup.py 声明
Torch >=2.1.0；此版本组合已通过上述模型对照，不声称等于官方历史环境或仓内第三方 Fork。

## 启动与请求

在本模型目录执行：

```bash
NAVRL_DEVICE=cuda .venv/bin/python -m uvicorn serve:app --host 127.0.0.1 --port 8000
```

`NAVRL_DEVICE` 默认 cuda，无 CUDA 时明确失败；cpu 只用于声明的准备/对照。
HTTP 是 ROS Function 的内部工作进程接口；NavRL ROS Adapter 已有验证候选，见下节。
`GET /health/ready` 返回模型身份和 busy 状态；`POST /infer` 输入为：

| 字段 | 维度与语义 |
| --- | --- |
| request_id | 调用关联 ID，最长 128 字符 |
| state | 8 维官方编码状态 |
| lidar | 36×4，`4m - clipped_range`，取值 [0,4] |
| dynamic_obstacle | 5×10，官方动态障碍编码，不能将检测缺失当全零无障碍 |
| direction | 世界坐标中的固定目标参考轴，水平且非零 |

请求只能包含有限数值。内部转为 batch=1 的 float32 张量。输出 `normalized_action`
和 `velocity_world` 均为三维；速度使用官方 cfg 中 1m/s 的逐分量 action_limit。
它不是三维速度模长上限，也没有经过官方 Navigation 的无障碍直行分支、安全速度服务、
近目标调速、定高或停车逻辑。不能直接把模型返回值当作完整导航执行命令。

公共 runtime 保留 busy 槽直到实际计算结束；worker 退出关闭引擎。无模型热切换和自动设备回退。

## ROS Function 候选

`uav_inference_interfaces/srv/InferNavrl` 和 `uav_inference.navrl_node` 提供
`inference/navrl/infer`。请求为编码后固定尺寸张量，分别携带 state/lidar/obstacles
三个源观测Header；要求同一固定世界系、正采样时间、年龄与同步预算合法，推理后再次检查。
源Header原样返回；输出仅为raw PPO，不能直接驱动飞行。缺失或过期输入、时钟倒退、
模型身份异常、worker忙或不可用均返回明确失败。尚未注册模型manifest或部署组件。

模型环境准备后，在仓库根目录运行开发验证：

```bash
bash src/tool/navigation/planner/navrl/tools/verify_ros_inference.sh
```

该入口编译独立ROS overlay、启动localhost:18081真实CUDA worker，运行DDS客户端
并清理worker。已通过两次有效请求、七类非法输入拒绝及源Header保留；输入为合成
编码张量，不是实际地图/检测源时间。观测编码另有12组官方AST前缀数值对照、
距离排序/4m筛选/最多5个障碍和未就绪拒绝检查。接口源码变化后重新生成全部消费者，
不要混用镜像内旧uav_inference_interfaces。当前未验证取消/worker永久失联恢复或实时性能。

## 就绪与组合链路

Predictor在权重加载后执行两次真实前向预热，完成后公共runtime才发布ready；
不能把权重加载完成等同于CUDA可立即响应。该改动只作用于NavRL模型。
曾记录首个CUDA请求因冷启动超过ROS 0.2s超时，失败证据保留；增加预热后保持原超时
复跑通过。该短窗不证明持续20Hz或任意负载下的实时性。官方数值对照回归仍通过。

组合验证（合成深度/位姿驱动真实C++感知，再经真实DDS/HTTP/GPU）：

```bash
NAVRL_SENSOR_CHAIN=1 bash src/tool/navigation/planner/navrl/tools/verify_ros_inference.sh
```

该入口先运行ROS张量契约回归，再将实际地图端点与动态检测列表编码并调用InferNavrl，
验证前向墙面进入张量、源Header保留、真实CUDA输出，以及冻结/clock后旧请求被拒绝。
ROS adapter增加基于steady clock的时钟进度检查，避免冻结的ROS时间令旧采样无限有效；
时钟倒退世代也参与推理后检查。尚未验证完整取消、资源仲裁或永久失联恢复。
该链不发布运动参考，不是AirSim真实传感器或导航任务验收。

### 动作尺度提速实验（2026-11-27）

锁定 ROS 配置默认 `action_limit=1.0`；上游训练与 quick-demo 为 `2.0`，论文最大速度为 2 m/s。
开发实验可在启动 worker 前显式设置 `NAVRL_ACTION_LIMIT_MPS=2.0`，允许范围 `(0,2]`，
不改 checkpoint 或上游文件。该值是 actor 各轴动作缩放，世界系向量范数可能超过它，
不能直接当作已认证运动速度；任务速度球与 ORCA/高度约束仍由原生 safety 检查。
模型版本携带 `:action-limit-<值>`；ROS Function 的 `action_limit_mps` 必须声明同值，
不一致则拒绝输出。未指定时保留原 ROS 1 m/s 缩放与旧身份兼容。

GPU 固定输入对照可分别运行默认及 `NAVRL_ACTION_LIMIT_MPS=2.0` 的 `test_baseline.py`。
2 m/s 对照显式覆盖官方 loader 的动作尺度，不能称为未改配置的 ROS 基线。
飞行进展见 Demo validation 与 `dev/navrl/evidence/speed-ramp/`。
