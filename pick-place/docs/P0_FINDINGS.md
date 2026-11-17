# P0 资料核查与实机检查入口

核查日期：2026-11-16。公开资料首轮核查完成；本组实机检查尚未执行，P0 尚未全部完成。

课程仓库核查版本：`b4b72d1e5efdc770cfd12c34d311aa5c709d5e19`。以下链接固定到该版本，便于追溯。

## 1. 已获得的开发依据

| 结论 | 依据 | 适用边界 |
|---|---|---|
| 课程示例使用 PX100，机械臂有四个主要运动关节 | [控制示例](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/project/Robot_Workspace_SRC/scripts/arm_controller_demo.py)、[IK 教学](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/lab/week8/px100_ik.md) | 课程配置依据，本组实机型号及安装版本待核实 |
| 平台图片标注 RealSense D435i、RPLIDAR A3、二维云台、四自由度机械臂、Intel NUC 和 Create3 | [课程原图](https://rpai-lab.github.io/EE211-26Fall/assets/project/imgs/platform-diagram.jpg) | 已实际查看图片；图中示例机的编号不能当成本组分配编号 |
| 控制示例使用 ROS2 topic 和 Interbotix 消息 | 同上控制示例 | 是候选适配方式，不代表已经连接了这些接口 |
| 课程提供 ArUco → TF2 → IK 的教学路径 | [ArUco](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/lab/week8/aruco.md)、[TF2](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/lab/week8/tf2_intro.md)、[坐标转换示例](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/lab/week14/target_pos_from_camera_to_arm_frame.py) | 教学页标注 2024 年更新；当前方块是否有标记、是否允许添加标记仍需确认 |
| ROS2 Humble 是资料中的开发目标 | [环境配置参考](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/project/configure_dev_env.sh) | 不证明本组系统版本；该脚本含系统升级、源修改及未完成占位内容，不作为安装脚本运行 |

## 2. 候选控制接口

来自课程示例，等待现场图谱核实：

| 名称 | 类型／内容 | 用途 |
|---|---|---|
| `/px100/commands/joint_group` | `interbotix_xs_msgs/msg/JointGroupCommand`，组名 `arm` | 主要运动关节组命令 |
| `/px100/commands/joint_single` | `interbotix_xs_msgs/msg/JointSingleCommand` | 单关节命令；夹爪模式和数值语义尚需核实 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 示例订阅的关节反馈；现场也需检查命名空间 |
| `waist`, `shoulder`, `elbow`, `wrist_angle` | 示例中的四个主要关节 | 适配层按名称读取，不能假定消息数组顺序 |
| `gripper`, `left_finger`, `right_finger` | 示例注释中的其他关节 | 不把这三个名字理解成三个独立可控轴 |
| `px100/base_link`, `px100/ee_gripper_link` | TF 教学使用的 frame | 现场核实是否存在以及是否来自真实关节反馈 |

课程控制示例每 0.1 秒发布一组固定关节目标，不能直接用于只读检查。它未提供完整的动作结束判定、超时、夹取验证和任务取消处理，P1 需要补齐这些行为。停止重复发布也不代表舵机立即停止运动。

TF 教学中的 `use_joint_pub_gui:=true` 用于模型演示；不能在实机采集时用人工关节状态替代真实反馈。

## 3. 对抓取设计的影响

[PX100 厂商规格](https://docs.trossenrobotics.com/interbotix_xsarms_docs/specifications/px100.html)列出：4 自由度、没有腕部旋转轴、标称伸展距离 300 mm、夹爪开口 30–74 mm；50 g 工作负载有伸展限制。这里只用于初步可行性检查，实际夹爪、安装和安全工作范围由现场核实。

据此作出的设计推论：

- 不承诺任意六自由度末端姿态。先验证固定停车位置下的接近方向、俯仰角和可达位置。
- 随机方块朝向不一定能靠机械臂独立调整夹爪方向；必要时考虑底盘对齐、换接近位置或利用方块对称性，并实测验证。
- IK 的“求解成功”不代表路径无碰撞，也不代表目标在有效负载工作区。必须检查关节限位、前向运动学残差和路径。
- 教学 IK 示例中的坐标、模型索引和算法调用只是示例，不直接复制成实机抓取配置。

## 4. 视觉方案与坐标转换

课程链接的 ArUco 仓库现重定向至 [syw-robotics/ros2_aruco_realsense](https://github.com/syw-robotics/ros2_aruco_realsense)，README 已读取。其默认输入为彩色图像与相机内参，输出标记 ID 和位姿；示例启动相机时关闭了深度。因此不能把“深度定位”当成所有方案的必要条件。

候选路径：若当前允许并具备 ArUco 标记，先评估标记位姿定位；否则再选择颜色／轮廓与深度等方案。标记边长、字典、ID 和标记到实际夹取中心的偏移必须现场确认，不能使用仓库默认值代替测量。

| 候选接口 | 来源中的默认类型／意义 |
|---|---|
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/aruco_poses` | `geometry_msgs/msg/PoseArray` |
| `/aruco_markers` | `ros2_aruco_interfaces/msg/ArucoMarkers`，包含标记 ID |

相机话题与 frame 以现场消息为准。教学转换脚本硬编码目标坐标、使用 `camera_color_frame` 和最新 TF；正式实现需要按观测的真实 `frame_id` 与采集时间转换，处理 TF 缺失、过期及查询异常。相机光学坐标系与一般相机 frame 不得混用。

## 5. 当前规则与历史资料分开使用

当前 [HW_and_Project.md](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/HW_and_Project.md) 确认固定抓放 32 分、随机抓放加 10 分。

仓库的 [project_description.md](https://github.com/RPAI-Lab/EE211-26Fall/blob/b4b72d1e5efdc770cfd12c34d311aa5c709d5e19/assets/project/project_description.md) 明确标为 2024Fall，包含旧分值和 A/B 区流程；不得作为 2026 年规则。方块尺寸、随机范围、停车容差和放置判定在已核查的当前评分正文中没有明确数值。

仓库还包含 `cube.SLDPRT` 和约 85.7 MB 的 `Robot_Workspace_SRC/src.tar.xz`。本轮未解析 CAD 或下载该源码压缩包，因此没有据此推断尺寸或已安装驱动配置。

## 6. 实机只读采集

已准备 [collect_robot_inventory.py](../scripts/collect_robot_inventory.py)。它只查询环境和 ROS2 接口，将结果写入指定的新 JSON 文件；不发布运动命令、不调用业务服务、不启动机器人驱动、不修改配置。ROS2 CLI 查询可能启动自身的发现 daemon。

在本组机器人已配置好的 ROS2 终端运行；先确认 `ROS_DOMAIN_ID` 属于本组。将脚本放入学生自己的项目目录，不写入官方驱动目录。

```bash
# 在包含 scripts/ 的项目根目录：只显示将执行的命令
python3 scripts/collect_robot_inventory.py --plan

# robot-inventory.json 必须不存在，防止覆盖旧记录
python3 scripts/collect_robot_inventory.py --output robot-inventory.json
```

每条查询默认最多等待 10 秒，失败和超时也写入报告。报告只说明发现情况；未发现接口可能是环境未加载、驱动未运行、通信配置不一致或设备缺失，不能直接解释为硬件故障。脚本不会自动 source 或启动未知脚本。

连接规则见 [课程机器人说明](https://rpai-lab.github.io/EE211-26Fall/assets/project/robot_doc/)：`tony@192.168.8.xx`，`xx` 为本组编号 121—130。网页中的 121 是示例，图片中的编号也是示例，不据此连接其他组机器人。

## 7. P0 剩余交付

1. 本组机器人实际图谱与版本报告，确认 PX100 相关包、关节反馈和控制端点。
2. 现场确认夹爪模式、停止方式、关节限位和真实 TF 来源。
3. 确认方块尺寸／重量／标记及当前抓放区域规则。
4. 将实测结果回填 HARDWARE，定下 P1 的驱动适配方式。

本轮没有连接机器人、发布运动命令或运行课程控制示例。
