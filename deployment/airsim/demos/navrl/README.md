# NavRL 仿真与验收入口

本轮接受原始 Playground stage3、2 m/s 指令上限的迁移结果。
[验收与待办](../../../../docs/navrl/验收与待办.md)说明实际指标、改编边界及未完成项，
[acceptance.json](acceptance.json)锁定镜像、环境及证据身份。
这是 NavRL 策略与项目 native 安全扩展的验收，不是完整上游复现或可重建发布。

真实链路：LiDAR → native 地图/检测及完成 epoch → 144 射线观测 → 共享 CUDA worker
→ native checked 安全速度 → FollowReference 速度 Behavior → AS2 → PX4。
任务端调用公共 NavigateToPose；模型环境按[模型 README](../../../../src/basic_function/inference/models/navrl/README.md)准备。

## 固定验收配置

需已有验收镜像、`flight_board:v0.1.2`、有效显示会话、根 `.venv`、宿主 CUDA 模型环境，
以及完成地磁修复的 Playground 项目与配套 reference-query。
场景和工具路径从本机配置传入；不提交绝对路径。
DDS 要求 `net.core.rmem_max>=4194304`，见[DDS 配置](../../config/dds/README.md)；
临时调整须记录原值并在结束后恢复。入口会检查，不自行修改宿主设置。

```bash
.venv/bin/python deployment/airsim/demos/navrl/run_accepted.py \
  --playground-editor-project "$PLAYGROUND_PROJECT" \
  --magnetic-reference-query "$MAGNETIC_REFERENCE_QUERY" \
  --output dev/navrl/runs/stage3-acceptance
```

入口检查镜像完整 ID，固定 stage3、LiDAR、150m地图范围、零额外地图膨胀、
2 m/s上限及已验收环境。`--prepare-only` 只准备配置，不代表飞行验收。
本轮收尾只检查了新入口的参数和静态约束；飞行证据来自 `acceptance.json` 指定的原始轮次。
默认 `run.py` 仍是通用开发入口；其他 case、速度和地图配置不继承本轮通过。

## 构建与材料

`Dockerfile` 从锁定 onboard 基线构建 ROS/AS2/native；`Dockerfile.worker` 是独立 worker
构建候选。它们尚不能从干净基础重建验收诊断镜像中的平台临时修复，不能把重新构建标作已验收。
当前宿主 CUDA 推理拓扑已真实运行；容器 GPU 和板端交付另列 TODO。

历史增量 Dockerfile 是诊断材料，已移至本机 `dev/navrl/closeout/history/docker/`，
不作为正式构建链。既有失败及原始日志保留在 `dev/navrl/evidence/`；
长期运行、构建和 Skill 不依赖这些本机档案。
