# Skill 候选与历史记录

这里收录项目复现中积累的 Skill 候选、专项参考和历史笔记。正式入口见 [AeroHub Skills](../README.md)。

## 待审阅的项目候选

| 项目 | 内容 | 入口 |
| --- | --- | --- |
| EVA Tracker | 架构与职责、ROS 接口、平台传感器、Planner 接续和 PC 执行诊断。保留原始补丁与校验清单。 | [回写记录](eva-tracker/README.md) |
| Multi-Convex MPC | 架构与检测链、ROS 里程计快照、滚动执行、三柱验证和节点边界。保留原始补丁与校验清单。 | [回写记录](multi-convex-mpc/README.md) |
| UAST | 仿真掩膜和模型输入一致性、Object Detection 对照、失跟复盘。 | [接入记录](UAST/README.md) · [掩膜一致性候选](UAST/uav-verify-simulator-mask-parity/SKILL.md) |

## 独立候选

| 候选 | 内容 | 入口 |
| --- | --- | --- |
| ROS 2 节点边界设计 | 按状态所有权、生命周期与执行回执划分节点。也是 Multi-Convex MPC 节点边界增量的基线。 | [候选正文](ros2-design-node-boundaries/SKILL.md) · [项目变体](multi-convex-mpc/ros2-design-node-boundaries/SKILL.md) |
| Planner 感知缺口评估 | 从实际消费者回溯感知输入，评估平台复用边界与外部模块需求。 | [候选正文](uav-assess-planner-perception/SKILL.md) · [选型案例](uav-assess-planner-perception/references/perception-gap-cases.md) |

## 历史复现记录

[D²SLAM](d2-slam/README.md) · [DPV-SLAM](dpv_slam/README.md) · [FAST-LIVO2](fast_livo2/README.md) · [PIN-SLAM](pin_slam/README.md) · [ROG-Map](rog_map/README.md)

## 阅读归档快照

EVA Tracker 与 Multi-Convex MPC 的候选正文、参考、补丁和哈希沿用原始字节。正文中有按原目录布局写成的跨 Skill 与仓库级链接，可从上级 [AeroHub Skills](../README.md) 或仓库根目录定位对应文档。节点边界案例引用的 `elastic-tracker-log-replay/SKILL.md` 路径属于历史引用，本目录没有对应草稿。

各项目入口保留证据出处。指向 GitHub 的链接对应固定提交，标注原工作区的路径仅用于回查该项目留存的证据。
