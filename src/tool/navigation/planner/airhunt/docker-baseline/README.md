# AirHunt Docker 离线基线工具

> **状态（2026-11-27）**：本工具停留在“预验证完成、三阶段未执行”。
> 已验证：Docker Desktop 引擎可用（4.100.0/WSL2，ver 29.9.3）、GPU 直通可用
> （`nvidia/cuda:12.4.1-base-ubuntu22.04` 容器内 `nvidia-smi` 成功，RTX 3060 6GB）。
> 未执行：`env/build/smoke` 三阶段（用户拍板改道 4090 服务器：本机 E 盘仅剩 ~10GB，
> 装不下 conda 环境+场景；6GB 显存跑不动 UE 渲染+感知栈；权重 GitHub 直连被 reset）。
> 服务器原生路径的实测记录见 `log/airhunt-server-20261127/`（证据目录，仓库外）。

上游仓库本身**没有任何 Docker 支持**（官方链路：Ubuntu 24.04 原生 + RoboStack Noetic + micromamba）。
本目录仅在本机 Windows + Docker Desktop 下提供"构建+ROS 图启动"离线基线能力，
不涉及 AirSim 场景、权重文件、VLM 推理——那些部分仍待 4090 服务器或直连 Linux 环境。

## 范围与定位

| 本基线验证 | 本基线不验证 |
| --- | --- |
| Docker Desktop 引擎 + GPU 直通 | AirSim 场景/CabinLake 渲染 |
| micromamba 创建 upstream `environment.yml` 环境 | 感知权重下载（SAM2.1 / Grounding DINO） |
| catkin 构建 13 个 ROS1 包 | VLM 推理（DashScope Qwen3-VL） |
| `roscore` + `roslaunch --nodes` 解析 `configs/navigation.launch` | 真实飞行 / 闭环导航 |
| 有界 timed roslaunch（90s，捕获节点列表与退出码） | 性能基准（延迟/精度/成功率） |

## 前置条件（本机已验证或预期）

1. **Docker Desktop**（本机版本 4.100.0，安装于 `E:\AIRHUB\tools\DockerDesktop`，WSL2 后端）。
2. **GPU 直通**：本机 RTX 3060 Laptop 6GB / NVIDIA 驱动 610.60；WSL2 已启用。
3. **磁盘**：E 盘当前 ~10GB 可用。环境绑定到宿主机目录（不在 vhdx），峰值 ~7–9GB；
   若 E 盘可用空间 < 1.5GB，基线应暂停并清理（`docker system prune` 不能缩小 vhdx，
   需手工删宿主工作目录）。
4. **网络**：conda-forge + robostack-staging 可达（本机 HTTP 200），pypi 可达。

## 构建与使用

### 1) 构建 bootstrap 镜像

```powershell
cd E:\AIRHUB\aerohub-pc-skill-rule-catalog\src\tool\navigation\planner\airhunt\docker-baseline
docker build -t airhunt-baseline:base .
```

镜像是壳：ubuntu 24.04 + micromamba。image 体积 ~200MB（最小镜像）。

### 2) 三阶段运行

宿主准备：

```powershell
$WORK = "E:\AIRHUB\log\airhunt-docker-20261127\work"
$SRC  = "E:\AIRHUB\AirHunt"
$BASE = "E:\AIRHUB\aerohub-pc-skill-rule-catalog\src\tool\navigation\planner\airhunt\docker-baseline"
New-Item -ItemType Directory -Force -Path $WORK | Out-Null
```

CPU/内存绑定（catkin 占 4-6GB RAM，8GB VM 内避 OOM）：

```powershell
docker run --rm `
  --memory=6g --cpus=6 `
  -v "${SRC}:/mnt/airhunt-src:ro" `
  -v "${WORK}:/work" `
  -v "${BASE}:/mnt/baseline:ro" `
  airhunt-baseline:base env
```

如果 `env` 阶段成功，继续：

```powershell
docker run --rm `
  --memory=6g --cpus=6 `
  -v "${SRC}:/mnt/airhunt-src:ro" `
  -v "${WORK}:/work" `
  -v "${BASE}:/mnt/baseline:ro" `
  airhunt-baseline:base build
```

构建成功（devel/setup.bash 出现）后，冒烟：

```powershell
docker run --rm `
  --memory=6g --cpus=6 `
  -v "${SRC}:/mnt/airhunt-src:ro" `
  -v "${WORK}:/work" `
  -v "${BASE}:/mnt/baseline:ro" `
  --pid=host `
  airhunt-baseline:base smoke
```

> `--pid=host` 让容器内的 roscore 看到的 PID 命名空间与宿主一致，避免 roscore 绑定
> 到容器 netns 的 127.0.0.1 而外部不可达（WSL 内通常无此问题，但加 pid=host 最稳）。

## 证据文件

宿主工作目录 `work/` 下会产出：

| 文件 | 内容 |
| --- | --- |
| `logs/env-create.log` | micromamba 环境创建 stdout/stderr + 磁盘快照 |
| `logs/catkin-build.log` | catkin config/build 输出 |
| `logs/ros-smoke.log` | roscore 启动 + 节点列表 |
| `logs/roslaunch-parse.txt` | `roslaunch --nodes` 解析结果 |
| `logs/roslaunch-90s.log` | 90 秒 timed roslaunch 日志 |
| `logs/nodes-core.txt` / `nodes-after-90s.txt` | 冒烟前后 `rosnode list` |
| `logs/disk-snap.txt` | 阶段间 E 盘剩余空间 |

## 已知限制与下一轮

- **6GB VRAM 本机不足以跑 UE 场景 + SAM2-L + GDINO + Qwen-VL 同时在线**（传感器 bridge + 感知
  需要 ~6-9GB VRAM，与 UE 渲染争抢）。完整 episode 在 4090（24GB）上验证。
- **E 盘 ~10GB 无法装下 CabinLake.zip（2GB 压缩 / ~4GB 解压）+ 镜像环境**，无法在
  本机完成真实导航；envs-train/envs-test 共 26 个场景体积见任务 README 卡点表。
- **DashScope API key 未配置在本机**；Cloud VLM 调用是完整导航的前置依赖。
- ROS1 基线的产物（镜像环境包 LF 克隆）留宿主机，可复用做 Humble 迁移对比。
