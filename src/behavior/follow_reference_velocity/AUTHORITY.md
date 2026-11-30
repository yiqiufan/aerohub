# 速度通道执行权限候选

`execution_authority.py` 是真实ROS节点；默认 `output_enabled=false`、owner白名单为空。
仅当前受管外部速度通道已实现并进行无飞行器测试。每架机只运行一个权限节点，
与Behavior、状态及控制器使用同一车辆namespace和planning_frame。

## 资源与路由

权限节点在授予子token前获取已有 `uav_motion_resource.lease.MotionLease`，资源名
`navigation.navrl.velocity`；与System、SUPER、Tracker共用每车journal。
`motion_lock_dir` 或既有 `AEROHUB_MOTION_LOCK_DIR` 必须指向同一持久目录。
跨容器应共享该目录；各容器自己的默认 `/tmp` 不构成共同互斥。
不能在外层Tool重复获取同一个父锁。仅在新鲜低速与保持模式持续满足dwell、且无
待完成模式请求时清理journal。进程退出保留sticky记录，不以TTL清除崩溃记录。

| 端点 | 职责 |
| --- | --- |
| `execution/lease` | owner/session授予、释放子token |
| `execution/lease_state` | 当前授权与心跳，未拥有者不能续期 |
| `execution/<token>/controller/set_control_mode` | 绑定不可变token的原生模式代理 |
| `execution/<token>/controller/info` | 原生handler读取的模式反馈 |
| `execution/guarded_reference` | Behavior发布原子owner/session/token/seq与同源Pose/Twist |
| `execution/controller/set_control_mode` | 权限节点调用的实际控制器后端 |
| `execution/accepted/motion_reference/{pose,twist}` | 校验通过后实际控制器应订阅的参考 |

控制器实际mode服务和参考订阅必须显式接到上述后端与accepted入口。
普通motion_reference话题、其他模式服务以及thrust/trajectory等旁路须隔离或纳入
同一受管入口。当前尚未交付完整控制器launch路由，也未接入原生起降/路径消费者。
测试中“未连接旁路不产生输出”只证明测试拓扑，不能推广到任意部署。
该协议假定可信ROS域，token不是DDS安全认证或保密凭据。

## 生命周期

空闲节点不请求Hover，不抢占已有System owner。首次授予前要求外部已有owner或操作者
建立稳定保持及新鲜状态。token使用独立模式服务；旧请求不能借新会话重获权限。
模式请求等待实际后端响应，超时并不解除待完成请求；迟到SPEED回复不能在撤销后
重新激活流。每条参考独立校验身份、序号、原时间、模式后的新计算、观测时间、
世界坐标、速度上限及安全标志。无效帧不续期，到期检查也在消息入口执行。

断流后请求保持，只有实测停止后才能交接。无人接收的授予在启动期限后进入停止并
回收；权限进程崩溃则保留journal阻塞。当前不提供崩溃后自动清锁流程。
原生POSITION反馈用于受测保持通路。NavRL开发仿真已核查真实控制器停车及Land/disarm；
完整动态场景、重复可靠性及进程崩溃恢复未完成。

## 验证边界

`tests/verify_as2.sh` 固定onboard v0.1.2，构建实际共享锁包和本包，运行原生AS2宿主、
权限节点及DDS；控制器、定位和平台状态为夹具。包括并发owner拒绝、共享System锁
互斥、停止交接、sticky阻塞、旧token参考/模式隔离、迟到后端响应、无人接收授予回收。
正向重授予可在2秒内仅重试瞬时BUSY_OR_NOT_STOPPED，不重试身份或journal拒绝。
四次连续集成通过不等于实际飞行、跨容器全入口仲裁或进程崩溃恢复通过。
