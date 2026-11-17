# 模型、视觉与标定

日期：2026-11-17。公开模型用于开发，不代表本组实机已经标定。

## PX100

关节顺序 waist、shoulder、elbow、wrist_angle，轴为 Z、Y、Y、Y。standard/mobile 腰部安装高度为 0.05085/0.04293 m，上臂固定向量 (0.035,0,0.100) m，前臂 0.100 m，末端链长 0.063+0.023+0.027575 m。tcp_extension 只支持末端 +X 额外伸长，偏心工具需扩展模型。

来源：[standard URDF](https://github.com/Interbotix/interbotix_ros_manipulators/blob/humble/interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/px100.urdf.xacro)、[mobile URDF](https://github.com/Interbotix/interbotix_ros_manipulators/blob/humble/interbotix_ros_xsarms/interbotix_xsarm_descriptions/urdf/mobile_px100.urdf.xacro)。2026-11-16 检查的 blob SHA 分别为 `6e8500529c2a92615f31c6d687d3a5954e900be9`、`b882e75af79d4bebf2052f15268ff68c7a153e37`；链接分支会变化。

零位 TCP 为 standard (0.248575,0,0.1931) m、mobile (0.248575,0,0.18518) m，相对对应 base_link。IK 枚举肘部解与角度等价解、检查限位、选择可行路径；已通过独立 URDF 变换链和两模型共 200 组随机 FK/IK 回代测试。现场须比对 robot_description、安装型号、零位与限位。

路径采用关节线性插值，采样步长不超过 max_joint_step，检查连杆中心线、半径、地面、膨胀 AABB 和简化非相邻连杆距离。**不是全网格、连续碰撞证明或动力学仿真**；未完整建模底盘、相机、夹指、线缆与物体包络。须补障碍与载物余量，并核实驱动各轴同步时间轮廓、实际路径后，才能填写 path_reviewed。

[PX100 驱动配置](https://github.com/Interbotix/interbotix_ros_manipulators/blob/humble/interbotix_ros_xsarms/interbotix_xsarm_control/config/px100.yaml) blob 为 `a54c220f1b229e62b22b43db8f16bd439e6c546c`；[模式配置](https://github.com/Interbotix/interbotix_ros_manipulators/blob/humble/interbotix_ros_xsarms/interbotix_xsarm_control/config/modes.yaml) blob 为 `c2e8fd62242e407d7387cdb2c8ac52ad9c42d699`。协议参考 [xs_msgs](https://docs.trossenrobotics.com/interbotix_xsarms_docs/ros_interface/ros2/overview/xs_msgs.html)。这些是候选依据，未写入机器人。

## 视觉坐标

采用 OpenCV ArUco、IPPE 方形 PnP 双解和 LM 重投影细化，拒绝目标缺失／重复、负深度、重投影过大、朝向歧义、过期及过大倾斜。参考 [OpenCV 文档](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html)，实现锁定 contrib 4.11.0.86。

标记中心为原点，+X 向右、+Y 向上、+Z 朝纸面外；相机光学系 +X 右、+Y 下、+Z 前。标记 X/Y 必须与方块边方向一致，否则当前 yaw 约束无效。marker_size 是黑色外框实测边长（米），不含白边。是否允许标记、字典、ID、贴附与可见性均需现场核实。

列向量约定：p_base = T_base_camera @ p_camera；T_base_marker = T_base_camera @ T_camera_marker。抓取中心 = T_base_marker @ [marker_to_grasp,1]，偏移在标记局部系中；顶面标记到中心常为负 Z，但须实际测量。

云台运动时需要对应图像时刻的完整 TF 链；仅安装关系固定时可用静态外参。节点按图像采集时刻查 TF，不能使用最新 TF 代替。depth_point 已实现配准深度的三维点估计，但**没有无标记方块检测与朝向估计闭环**，不能视为现成替代方案。

## 外参工具

采集至少三个不共线的对应点，建议更多且覆盖操作空间；另外采集独立验证点，不可重复用拟合点自验。输入 JSON：

| 字段 | 内容 |
|---|---|
| parent_frame、child_frame | 基座、相机光学 frame |
| source_points、destination_points | N×3 相机点及对应基座点，单位米 |
| validation_source_points、validation_destination_points | 独立 M×3 验证点，M≥3 |
| max_validation_error_m | 查看验证结果前制定的最大误差门槛 |

运行 `python -B -m pick_place.calibration measured_points.json new_extrinsic.json`。SVD 刚体配准不允许缩放／反射，输出拟合 RMS 和验证误差，拒绝覆盖旧文件。hardware_verified 始终 false：工具不能证明点的真实性、对应性或独立性。核实后按相同父子方向发布 TF，保留原图、CameraInfo、测量记录和安装照片。

## 持物与验证边界

VisualEvidence 融合时间接近的视觉抓取中心、当前 FK TCP、指间距和 odometry。目标接近 TCP 且指间距在标定载物区间才判 HOLDING；目标远离且夹爪张开／接近空闭合才判 EMPTY；其余 UNKNOWN。放置还要求释放后目标在配置 AABB 内。

抓取／携带期间必须持续看见标记；遮挡会导致无法验证或停止。该方法不是夹持力传感器，必须用空抓、夹住、滑落、遮挡与放置失败实测校准。静态视觉重合不能证明可靠夹持。

合成图像运行真实检测算法，主场景位置误差约 3.89 mm，仅反映该虚拟相机与像素栅格下的结果。18 个样例：8 个完成软件闭环、7 个要求重对齐、2 个位姿歧义、1 个倾斜拒绝。全部结果保留，不能将 8/18 当实机成功率。执行器和物体反馈仍为脚本，没有接触、摩擦和负载仿真。
