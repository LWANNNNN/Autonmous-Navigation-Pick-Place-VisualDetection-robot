# Pick & Place 项目文档入口

更新日期：2026-11-17。当前没有实机；软件已覆盖 PX100 模型、ArUco 感知、规划、驱动适配、ROS2 节点及状态机。76 项测试、11 种控制场景与合成图像闭环用于离线验收；真实 ROS2 与实机验收尚未进行。

先看 [STATUS](STATUS.md) 了解完成与剩余项；运行看 [DEPLOYMENT](DEPLOYMENT.md)，接口看 [ROS_API](ROS_API.md)，标定与算法边界看 [MODEL_AND_VISION](MODEL_AND_VISION.md)。

## 阅读顺序

1. [PLAN.md](PLAN.md)：评分要求、任务依赖、交付物和验收门槛。
2. [HARDWARE.md](HARDWARE.md)：课程文档已知信息、实机待核实清单和标定记录。
3. [INTERFACES.md](INTERFACES.md)：模块职责、输入输出、状态与错误处理的设计草案。
4. [EXPERIMENTS.md](EXPERIMENTS.md)：实机测试流程、实验记录模板和结果统计规则。
5. [P0_FINDINGS.md](P0_FINDINGS.md)：课程代码与硬件图的核查结论、历史资料差异、实机采集入口。
6. [OFFLINE_DEVELOPMENT.md](OFFLINE_DEVELOPMENT.md)：无实机期间的开发安排、已实现代码与运行方式。

## 信息状态

- **课程文档已确认**：有课程网页依据；不代表已经检查本组机器人。
- **实机已确认**：必须附机器人编号、日期和输出或测量记录。
- **设计建议／草案**：用于组织开发，需通过实机接口和实验验证后采用。
- **待确认**：不得据此生成未经核实的控制参数。

文档没有填入的型号、ROS2 名称、尺寸、标定矩阵或测试数据，均不能理解为默认值。

## 协作约定

- 当前由主智能体直接处理，不启动子智能体。
- 在 PLAN 中更新任务状态，在 HARDWARE 中登记确认事实，在 EXPERIMENTS 中保存实测证据。
- 修改公共接口时同步更新 INTERFACES，并记录受影响的任务。
- 每次交接至少说明：完成了什么、改动文件、验证证据、阻塞项、下一步。
- 后续需要独立任务单时，再建立 `docs/tasks/`；每份任务单注明负责文件、依赖、交付物和验收标准。
- 实机测试一次只由一个控制入口指挥运动；代码完成、离线验证通过和实机通过分别记录。

## 当前下一步

离线软件和运行文档已交付。下一步需要实机：按 P0_FINDINGS 采集接口，依 DEPLOYMENT 核对、标定、预览、单动作测试、整场验收；现场阈值与成功率不由合成结果代替。

## 资料来源

- [课程 Final Project 要求](https://rpai-lab.github.io/EE211-26Fall/HW_and_Project/#final-project)
- [机器人配置与使用说明](https://rpai-lab.github.io/EE211-26Fall/assets/project/robot_doc/)

两个页面的正文已读取。硬件页面标注的更新时间为 2026-09-28；平台标注图、PX100 厂商规格及部分课程外链已核查，范围与版本见 P0_FINDINGS，未核查项不据此视为已确认。
