# NavRL 核查工具

`verify_source.py`只检查来源身份；不运行模型或飞行。
`test_observation.py`使用Inference模型专属环境对照官方编码和分支，不能使用缺Torch的根工具环境。
`test_navigation_cycle.py`以注入传输验证真实编码与生命周期，不等于ROS/CUDA/物理安全。
`test_voxel_snapshot.cpp`与native/common/tests/occupied_boxes.cpp验证不可变快照和精确体素并集。

`geometry_certificate.py`是独立的两秒匀速点到AABB最小距离oracle；调用方用实际半径/余量比较。
它不读取地图、不确认源身份、不模拟实际动力学；使用前须校验同epoch、坐标与有限数值。
物理回放必须保留原始请求及其真实地图，不可为了通过接口而补空图。

早期 `check_checked_action.py` 等服务回放工具及native/navigation_runner/tests/verify.sh
包含旧请求布局；部分尚未适配新增的occupied几何字段，保留为历史对照。
最终镜像下已执行的回归范围以正式验收记录为准，不将这些入口整体宣称可通过。
迁移到新契约及同epoch真实几何夹具列在[待办](../../../../../../docs/navrl/验收与待办.md)。
