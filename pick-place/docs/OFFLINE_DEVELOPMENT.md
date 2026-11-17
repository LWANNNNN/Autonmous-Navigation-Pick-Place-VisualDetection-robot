# 无实机期间的开发与验证

更新日期：2026-11-17。用户暂时没有实机。软件已扩展到模型、视觉、规划、ROS2 适配与标定工具；当前交付见 [STATUS](STATUS.md)，部署见 [DEPLOYMENT](DEPLOYMENT.md)。

## 当前已实现

- [motion.py](../pick_place/motion.py)：机械臂后端协议与单次关节运动监督器。
- [simulation.py](../pick_place/simulation.py)：确定性软件模拟后端和演示入口。
- [gripper.py](../pick_place/gripper.py)：夹爪动作接口与命令反馈检查，开合完成与持物验证分离。
- [task.py](../pick_place/task.py)：抓取、携带准备、放置状态机；单任务互斥、请求去重、底盘停稳与持物检查。
- [offline.py](../pick_place/offline.py)：人为感知结果的场景运行器与 JSON 报告。
- [离线配置](../configs/offline_demo.json)：仅供软件测试的关节、路点和超时参数。
- [关节测试](../tests/test_motion.py)、[夹爪测试](../tests/test_gripper.py)、[任务测试](../tests/test_task.py)：原有 39 项测试；加上几何/视觉、适配/证据及 ROS 假传输接线测试，当前共 76 项。
- geometry/kinematics/planning：变换、公开 PX100 FK/IK、七路点和简化路径筛查。
- vision/evidence：真实 OpenCV 标记检测、PnP、注册深度点与多源持物判据。
- interbotix/ros_nodes/configuration/calibration：驱动适配、ROS 节点、配置门槛、外参工具。
- perception_demo：合成图像检测到状态机执行的闭环；scripts/validate_all.py 生成带哈希的完整离线报告。

基础状态机不需要 ROS2；完整测试需要 requirements.txt 中的 NumPy/OpenCV。先激活本项目 `.venv`，在项目根目录执行：

```bash
python -B -m unittest discover -s tests -v
python -B -m pick_place.offline --scenario all
python -B -m pick_place.offline --scenario success --output new-offline-report.json
```

演示使用 `test_joint_a`、`test_joint_b` 和人为测试参数，没有 PX100 控制端点、网络访问或运动命令。它按步长改变关节数值，并按场景生成夹爪完成与持物观测。它不是 Gazebo 或物理仿真，没有动力学、碰撞、物体几何或真实感知模型。只有 `simulation_only: true` 的配置会被离线入口接受。

## 接口行为

`JointBackend` 定义读取反馈、发送关节目标和停止三个方法；已有模拟后端与 InterbotixBackend，后者通过 ROS2 节点接线，只有明确启用执行及配置过关后才能发运动命令。

`JointMotion.start()` 接受关节目标、当前单调时间和超时。限位、位置容差、反馈有效期、到位保持时间必须由调用者明确提供。每次目标需要包含配置中的所有受控关节；反馈可以包含额外关节，但按名称读取，不依赖数组顺序。

`poll()` 由同一线程周期调用。处于误差范围内且持续收到更新的反馈满保持时间后，报告关节到位。它不证明速度为零、底盘停稳、无碰撞或抓取成功。调用者必须保持轮询；这不是独立于进程运行的硬件 watchdog。

反馈使用与源数据年龄对应的单调时间；缓存样本不能因再次读取而重新计时。ROS 适配已按 header 时间计算数据年龄并映射到单调时钟；拒绝零时间、未来或过期值。

超时、反馈故障和取消触发后端停止接口。只有后端明确确认已停止，取消才报告成功；未确认停止时锁住实例，不接受新运动。不能用“停止命令已发送”或“停止发布 topic”实现确认。当前未提供自动解除故障锁的方法，真实恢复流程留待实机验证。

`GripperAction` 只接受语义化 `OPEN` / `CLOSE` 和唯一命令 ID。完成反馈必须对应本次命令且比开始时间更新；不预设夹爪命令单位、力矩、开口或电机模式。停止接口约定为保持当前持物状态，不自动开爪或关闭力矩。

`PickPlaceTask.submit(operation, request_id, now=...)` 接受 `pick`、`prepare_transport`、`place`。`poll()` 推进当前任务，`cancel=True` 中止。`mode` 表示 READY／HOLDING／TRANSPORT_READY／FAULT；`records` 和 `events` 保存本实例结果与阶段记录。请求去重只在当前进程实例有效，不提供重启后的持久化去重。运行中异常会尝试停止两类执行器并锁定 FAULT，不自动重试。失败结果将持物状态保守地标为 UNKNOWN。

`Observer` 提供有时间戳的底盘停稳、持物与放置判据。任务持续检查，验证阶段要求阶段开始后的新观测。已有脚本化观测及 VisualEvidence；后者接收视觉、关节、odometry，但尚无实机数据验收。TRANSPORT_READY 不是永久导航许可；实时 allow_base_motion 及接收端心跳超时规则见 ROS_API。

所有七个路点在创建任务时检查名称、有限数值与限位；上游 GraspPlanner 另做 IK 和简化路径筛查。place 可在 pick 后直接调用，也可在 prepare_transport 后调用；实际底盘移动不在离线演示范围内。

## 历史验证结果（2026-11-16 基础版本）

2026-11-16，在本地 Windows/Python 环境完成：

- 39 项测试通过，包含关节／夹爪反馈检查、错误停止处理、请求去重、完整流程、连续两轮任务和故障后禁止新动作。
- 11 种场景符合预期：完整成功、空抓、持物未知、放置失败、放置未知、机械臂超时、夹爪超时、取消、底盘移动、持物丢失、停止失败。
- 软件层的完整成功仅表示虚构观测驱动的状态机按预期结束。旧的 `python -B -m pick_place.simulation` 仍可演示单次关节运动，不代表夹取成功。
- 这些结果不计入 EXPERIMENTS 的任何实机成功率，也不证明 PX100 可达性。

## 当前验证和下一步

完整报告运行 `python -B scripts/validate_all.py --output-dir artifacts/新的目录`，包括单元测试、控制场景、图像闭环、配置拒绝门槛及源码哈希。已完成之前列出的坐标转换、PX100 模型和适配开发。下一步按 DEPLOYMENT 进行实机采集、标定、预览与物理验收；没有实机时保持这些项未通过。
