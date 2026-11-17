# 部署与现场运行

更新：2026-11-17。当前没有机器人，本机是 Windows，未装 ROS2；已验证的是 Python 软件、模拟传输和包安装。以下 ROS2 命令为已实现接口的部署步骤，尚未在 Linux/ROS2 Humble 实跑。

## 1. 保留课程环境，先采集

使用课程分配的机器人账号和 IP，不将示意图中的 123 号当本组设备。把工程放在自己的学生工作目录，如 `~/EE211_26Fall/name_ws/src/rpai_pick_place`，不要覆盖共享 `~/ros2_ws`。下文从本工程根目录运行。

先按课程说明 source 已安装的 ROS2 和机器人驱动环境，不重复启动驱动：

```bash
source /opt/ros/humble/setup.bash
# 按现场实际路径 source 既有机器人工作区 install/setup.bash
python3 scripts/collect_robot_inventory.py --output inventory-new.json
```

采集脚本只做发现与接口查询，不发控制命令。对照 HARDWARE/P0_FINDINGS 核实型号、关节名、topic、TF、工作模式、驱动轮廓与停止方式。脚本没有自动测量这些物理参数。

## 2. 安装本项目 Python 环境

机器人系统 Python 应与其 rclpy ABI 匹配（Humble 通常为 Ubuntu 22.04/Python 3.10）；不要把 Windows `.venv` 复制过去。创建新环境并保留系统 ROS Python 包：

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pip install --no-deps -e .
python -c 'import rclpy, cv2, numpy; import interbotix_xs_msgs.msg; print(cv2.__version__, numpy.__version__)'
python -B -m unittest discover -s tests -v
```

需要系统已提供 venv、rclpy、tf2_ros、消息包与 Interbotix 驱动。依赖缺失时先修正课程环境，不使用不匹配的系统 Python。实现直接解码 Image，不依赖 cv_bridge 的 NumPy ABI。部署环境仍须核对 NumPy/OpenCV 与已有库的兼容性。

本项目也提供标准 ament_python 的 package.xml、resource、setup.cfg 和 launch，可在独立工作区 colcon build 后 `ros2 launch rpai_pick_place pick_place.launch.py config:=绝对路径 execute:=false`。该 colcon 路径尚未实测，需确保构建和执行选中同一个 Python 及 OpenCV。首次联调推荐下述 `python -m` 入口，明确解释器且不依赖 colcon 脚本路径。

## 3. 填写配置，先预览

复制 `configs/robot.template.json` 为本组私有 `robot.json`。禁止直接照抄 tests 中的 synthetic_config 或 perception_demo 的虚拟参数。

| 配置部分 | 需要的现场依据 |
|---|---|
| model_variant、joint_limits、tcp_extension | 实际 URDF、零位、限位、工具长度；限位不能扩大到公开参考模型以外 |
| frames、topics、vision | topic/TF 发现；相机流与 CameraInfo 一致；标记字典、ID、黑框实测边长 |
| planning、workspace | 标记到抓取中心偏移、方块宽、夹爪开口、朝向容差、清空高度、地面和障碍包络 |
| carry_position/pitch、place_position | 基座坐标系下实测且经路径审查的携带与放置位姿 |
| monitor、task | 实测误差、反馈间隔、完成保持时间与超时 |
| driver | 真实位置/PWM模式、关节顺序、指关节名、开闭方向与结束/停止保持 PWM、指间距及静止阈值 |
| evidence | 有物/空爪/张开指间距，视觉到 TCP 误差界，放置区域、odometry 停稳阈值 |
| commissioning | 本组 robot_id、实测 calibration_id；完成硬件/路径检查后才将对应布尔值置 true |

所有长度用米、角度用弧度；driver PWM 是原始驱动量，不是百分比。模板限制绝对值不超过 885 只是输入上限，不代表适合本夹爪的工作电流或保持力。夹爪开闭及保持命令须按现场电机型号、模式和负载实测。fixed_marker_pose 可保持 null；只有使用 fixed 目标模式时必须填入有效 T_base_marker。

```bash
python -B -m pick_place.configuration /absolute/path/robot.json
python -B -m pick_place.configuration /absolute/path/robot.json --execution-check
```

未填写模板应返回 ready=false 和退出码 1，这是预期。ready=true 只表示配置结构与数值门槛通过，不等于实机可运行。外参按 MODEL_AND_VISION 操作并进入实际 TF 链；本程序不悄悄发布假外参。

两个终端都 source 同样环境，启动视觉和只读任务节点：

```bash
python -B -m pick_place.ros_nodes vision --ros-args -p config:=/absolute/path/robot.json
```

```bash
python -B -m pick_place.ros_nodes task --ros-args -p config:=/absolute/path/robot.json -p execute:=false
```

监视 `/pick_place/vision_status` 与 `/pick_place/status`。预览请求会返回路点但不创建运动命令 publisher。核对目标位姿与实测坐标、7 个路点、FK/IK 和碰撞余量；不要仅因图像出现标记就跳过几何检查。

## 4. 现场启用与任务调用

完成上表核实、小范围驱动/停止测试、路径检查之后，在现场受控条件启用 `execute:=true`。这些条件未完成前保持 false。单一控制者操作，不要同时运行课程 arm_demo 与本模块。

下面是 Bash 消息格式，按上一条成功结果逐条发送；不是一口气发布：

```bash
ros2 topic echo /pick_place/status std_msgs/msg/String
ros2 topic pub --once /pick_place/request std_msgs/msg/String '{data: "{\"operation\":\"pick\",\"request_id\":\"run01-pick\",\"target_mode\":\"vision\"}"}'
ros2 topic pub --once /pick_place/request std_msgs/msg/String '{data: "{\"operation\":\"prepare_transport\",\"request_id\":\"run01-carry\"}"}'
# 需要中间搬运时，由总调度按 ROS_API 互锁导航，到位后重新确认停稳。
ros2 topic pub --once /pick_place/request std_msgs/msg/String '{data: "{\"operation\":\"place\",\"request_id\":\"run01-place\"}"}'
```

fixed 模式只更换 pick 的 target_mode，两种模式使用同一状态机。固定路点不替代实时持物验证。place_position 对应已测量停车位，导航停车偏差超出容差时须重新对齐，不能沿用不匹配坐标。

取消示例（仅当对应 place 正在运行）：

```bash
ros2 topic pub --once /pick_place/request std_msgs/msg/String '{data: "{\"operation\":\"cancel\",\"request_id\":\"run01-place\"}"}'
```

取消不是急停；软件必须收到停止后新鲜反馈才确认。FAULT/STOP_UNCONFIRMED 时保留记录，按现场停止方式处理，检查负载和关节状态，不自动松爪、回原点或重试。进程异常退出也不保证驱动自动停止。

## 5. 留证与验收

建议记录：节点输出、request/status、RGB/CameraInfo、JointState、odometry、tf/tf_static（名称以现场配置为准），同时保存 robot.json、外参原始点、代码哈希、机器人编号和场景照片。固定抓放先逐项验证，再按 EXPERIMENTS 做连续流程；随机位置和朝向覆盖中心、边缘、不可达、丢帧、遮挡和滑落。

本项目离线报告不可填入实机成功率。没有标记可用或携带中看不见标记时，当前视觉证据方案不满足现场要求，必须调整标记／相机布局或实现另一个经验证的感知方案；不能关闭 UNKNOWN 判据凑成功。
