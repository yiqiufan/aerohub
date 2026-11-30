# 宿主GPU容器前置条件

当前实际宿主有RTX4090与可用驱动；Docker29.9.2可访问，但缺nvidia-ctk与CDI规格。
`docker run --gpus all`报`failed to discover GPU vendor from CDI`。
实际宿主的`sudo -n true`需要密码，本会话不能代为提升；不请求用户提供密码。

NVIDIA官方说明，纯CDI主机可以安装`nvidia-container-toolkit-base`并生成CDI设备规格：
[CDI说明](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html)、
[安装说明](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)。
本入口是独立的主机准备，不是模型setup；不会安装GPU驱动、改Docker daemon.json或重启Docker。

先在仓库根审阅计划；需要管理员在真实主机终端执行一次：

```bash
bash deployment/airsim/demos/navrl/prepare_host_cdi.sh
sudo bash deployment/airsim/demos/navrl/prepare_host_cdi.sh --apply
docker run --rm --network none --device nvidia.com/gpu=all onboard_computer:v0.1.2 nvidia-smi -L
```

脚本复用已有仓库、key与CDI规格，缺失时才添加；新装基础包固定为官方当前1.20.2-1。
保留已有不兼容规格时会继续显式失败，不能通过覆盖未知本机配置强行通过。
显示GPU不等于真实模型通过；完成后仍须在worker候选镜像实际跑CUDA模型、HTTP/ROS及原飞行矩阵。
现有worker镜像仅通过无挂载CPU严格加载与合成forward，尚未通过容器GPU验收。

已预备显式容器worker启动选项（尚未通过容器CUDA/飞行验收）：

```bash
# 先完成宿主CDI及DDS准备，再按Demo说明启动；默认仍是已验证的host开发worker。
.venv/bin/python deployment/airsim/demos/navrl/run.py --worker-backend container --worker-image aerohub/navrl:worker-candidate --case normal --output log/navrl/container-normal
```

入口将worker镜像标签解析为实际ID后启动，使用标准CDI设备，不挂载宿主模型环境、源码或驱动库。

2026-11-26 部署决策：当前Docker GPU入口的阻碍归属宿主Toolkit/CDI，不能由该报错推断
onboard镜像缺陷；本阶段明确采用默认`--worker-backend host`推进Playground迁移验证。
worker继续使用模型专用uv环境及公共Inference接口，ROS和运动执行保留在容器。
不为修复宿主CDI重建团队onboard镜像。正式GPU容器保留为交付未完成项，主机具备CDI后再启用
已有container入口验证；宿主路径的成功不得改写成容器自包含成功。
