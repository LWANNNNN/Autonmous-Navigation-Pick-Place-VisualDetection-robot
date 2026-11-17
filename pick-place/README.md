# EE211 Pick & Place

更新：2026-11-17。无实机期间的软件交付已覆盖任务状态机、PX100 运动学与路径筛查、ArUco 视觉定位、坐标变换、标定工具、ROS2 节点与 Interbotix 适配。默认只预览规划；实机模板中的待测数值保留为空，不能直接驱动机器人。

## 运行

本工作区已有 `.venv`。Windows PowerShell 在项目根目录执行：

```powershell
.\.venv\Scripts\python.exe -B -m unittest discover -s tests -v
.\.venv\Scripts\python.exe -B -m pick_place.offline --scenario all
.\.venv\Scripts\python.exe -B scripts/validate_all.py --output-dir artifacts/my-new-validation
```

新环境需 Python 3.10+，在虚拟环境安装 `python -m pip install -r requirements.txt` 及 `python -m pip install --no-deps -e .`。基础状态机只依赖标准库，完整测试、视觉与运动学需要 NumPy 和 OpenCV。本机执行环境为 Windows/Python 3.14；Python 3.10 语法已检查，ROS2 Humble/Linux 运行兼容性尚待验证。

`--scenario success` 演示抓取、携带准备、放置；`--scenario all` 同时验证 11 种场景。故障场景得到预期失败结果时，属于测试通过，不是机器人任务成功。`--output 新文件.json` 保存结果和代码／配置哈希，拒绝覆盖旧文件。

## 进度与边界

- 当前交付含 76 项自动测试、11 种控制场景及合成图像端到端验证，报告见 [STATUS](docs/STATUS.md)。夹爪和物体反馈仍是脚本模拟，不代表真实抓取成功率。
- [离线配置](configs/offline_demo.json)使用虚构关节和数值，不是 PX100 参数。
- 运动学、视觉、简化路径筛查和 ROS2 适配代码已实现；P0 实机核查、实际标定、ROS2 中间件联调、导航互锁和物理验收未完成。
- 故障后不自动回原点、松爪或重试；恢复策略留待实机确认。

从[部署指南](docs/DEPLOYMENT.md)、[现有 ROS2 接口](docs/ROS_API.md)、[模型与视觉](docs/MODEL_AND_VISION.md)开始。完整[文档入口](docs/README.md)、[离线开发说明](docs/OFFLINE_DEVELOPMENT.md)、[阶段计划](docs/PLAN.md)保留任务与验收依据。
