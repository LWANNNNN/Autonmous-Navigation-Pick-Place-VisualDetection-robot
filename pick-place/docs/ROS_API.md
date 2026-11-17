# 已实现的 ROS2 接口

日期：2026-11-17。实现见 `pick_place/ros_nodes.py`、`interbotix.py`。本文件描述现有代码；真实 ROS2 中间件、topic 名称和驱动语义尚待现场核对。

| 节点 | 输入 | 输出 |
|---|---|---|
| vision_node | RGB Image、CameraInfo、图像采集时刻的 TF | target、vision_status，均为 std_msgs/String 内嵌 JSON |
| task_node | JointState、Odometry、target、request | status；execute=true 且配置过关后才创建运动命令 publisher |

名称取自 JSON 配置，模板名称是候选值。相机支持 rgb8、bgr8、mono8 和行填充；拒绝裁剪／binning、尺寸不符、过期图像和 TF 缺失。使用 CameraInfo.k/d，故模板对应原始 RGB 图像；不能将去畸变图像与原始畸变参数混用。

## 消息

目标示例（数值仅表示格式）：

```json
{"valid":true,"stamp":1234.5,"frame":"px100/base_link","marker_id":7,"matrix":[[1,0,0,0.14],[0,1,0,0],[0,0,1,0.075],[0,0,0,1]],"reprojection_error_px":0.2}
```

matrix 是 T_base_marker，米制。stamp 是原始图像 ROS 时间秒。无效消息带 valid=false、stamp 和 reason。适配层保留源数据年龄，映射到单调时钟；重复读取不会刷新缓存时间。设备须时钟同步。

逐条请求，不是 JSON 数组：

```json
{"operation":"pick","request_id":"run01-pick","target_mode":"vision"}
{"operation":"prepare_transport","request_id":"run01-carry"}
{"operation":"place","request_id":"run01-place"}
{"operation":"cancel","request_id":"run01-place"}
```

pick 支持 vision（默认）或 fixed。fixed 采用已测量的 fixed_marker_pose 生成路点，但仍需要实时视觉验证持物／放置；固定模式不是盲抓。取消 ID 必须匹配当前活动任务。

终态为 SUCCEEDED／FAILED／CANCELED／UNVERIFIED，入口错误为 REJECTED，预览为 PREVIEW_ONLY。结果含 request_id、operation、state、stage、reason、holding、started_at、finished_at、stop_confirmed。结果时间是单调时钟，不是日期；预览另附七路点 plan。空闲心跳不带请求结果，调度须匹配 ID。每条状态均有 allow_base_motion，默认 false。

去重只在当前进程有效：同一 ID 不重复执行，改操作会拒绝；重启后不得盲重发旧 ID。FAULT 无自动复位接口，必须保存记录、现场处理并核对实际状态后重启。预览不创建可执行任务。

## 导航交接

1. 导航停车，odometry 确认持续停稳，再发 pick。
2. 等待该 ID 成功，再发 prepare_transport。
3. 携带成功后，持续收到新鲜 allow_base_motion=true 才能搬运。许可要求实例空闲、TRANSPORT_READY 且实时 HOLDING。
4. 到达放置位后停稳，再 place。不搬运时可在 pick 成功后直接 place。
5. place_position 必须是本次停车位下的机械臂基座相对坐标，不能填旧世界坐标。

**导航端须实际执行互锁**：收到 false、字段缺失，或超过约定期限未收到心跳，就停止并撤销许可；建议期限不超过 task.observation_timeout。不能缓存一次 true 永久放行。状态约 20 Hz，可靠 volatile QoS、队列深度 10；接收端用本地接收时间检查心跳，重连默认禁止。机械臂操作期间不得移动底盘。

任务端检查 odometry，但不接管 cmd_vel、不取消 Nav2 action，也不是底盘急停。互锁要落实在本组总调度／导航控制入口。BASE_REALIGN_REQUIRED 的 base_translation_xy_m 只是基座系几何建议，未经过导航碰撞规划；仅在空爪且操作尚未启动时，经导航确认后重新停车，再以新图像规划。四轴 PX100 无独立腕部 yaw，不保证所有朝向都能原地抓取。

## 底层执行

机械臂用 Interbotix JointGroupCommand，group、关节顺序由配置明确，当前支持四关节位置模式。夹爪用 JointSingleCommand 的已核实 PWM 模式；开合、结束保持及停止保持的 PWM 分别标定。

到位要求新的命名关节反馈持续满足误差；夹爪完成要求新的稳定指间距。停止手臂发送当前测量位置作保持目标，停止夹爪发送配置保持 PWM，不自动开爪或卸力。只有命令后新鲜静止反馈才确认停止。驱动的时间轮廓和停止效果须实测；丢失反馈或退出时可能 STOP_UNCONFIRMED。这不是独立硬件 watchdog。
