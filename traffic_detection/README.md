# traffic_detection —— 红绿灯 / stop sign 检测

一个**可以单独拷走**的检测模块：复用旧仓库训练好的 YOLOv8 模型（`best_openvino_model`），
不重新训练；启动后每 `0.5 s` 扫描一次相机视野，把结果编码成 4 个整数发给导航。

```
0 = negative   视野里没有红绿灯 / stop sign
1 = green      绿灯
2 = red        红灯
3 = stop_sign  停止牌
```

默认通过 ROS 2 话题发布：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/traffic_detection/state` | `std_msgs/Int32` | **导航订阅这个**，值 0/1/2/3 |
| `/traffic_detection/debug` | `std_msgs/String` | JSON：类别、置信度、框、推理耗时、投票窗口 |
| `/traffic_detection/image_annotated` | `sensor_msgs/Image` | 画框图（默认关闭） |

> 接口都没写死：话题名、消息类型（Int32/Int8）、检测频率、阈值都在 `config/config.yaml` 里改。

---

## 1. 目录结构

```
traffic_detection/
├── run.py                     # 启动入口（ROS 节点 / self-test 都走这里）
├── config/config.yaml         # ★ 所有可调参数都在这里
├── models/best_openvino_model # 部署模型（best.xml / best.bin / metadata.yaml）
├── traffic_detection/
│   ├── protocol.py            # 0/1/2/3 编码 + 类别名映射
│   ├── config.py              # YAML 加载 / preset 合并 / 参数校验
│   ├── preprocess.py          # letterbox + 归一化
│   ├── postprocess.py         # YOLOv8 原始输出解码 + 分类别 NMS
│   ├── engine.py              # OpenVINO 推理
│   ├── pipeline.py            # 预处理→推理→后处理→单帧决策
│   ├── decision.py            # 多帧投票
│   ├── ros_node.py            # ROS 2 节点（定时器 + 话题）
│   ├── draw.py                # 标注图
│   └── selftest.py            # 不依赖 ROS 的单图自检
├── scripts/start.sh           # 启动脚本
├── examples/subscribe_state.py# 导航侧订阅示例
├── tests/                     # 纯算法单元测试（不需要 ROS/模型）
└── requirements.txt
```

模型沿用旧仓库 `detection/best_openvino_model`，**没有重新训练**。
仓库里另外 5 个 `.pt` 是训练权重，本模块不直接加载（原因见第 7 节）。

---

## 2. 机器人上部署（5 步）

### 2.1 拷贝

把整个 `traffic_detection/` 文件夹放到大项目里，例如：

```bash
~/ros2_ws/src/EE211_project/traffic_detection/
```

文件夹是自包含的：代码 + 模型 + 配置 + 启动脚本，不依赖旧仓库的其它文件。

### 2.2 装依赖

ROS 2 侧（一般镜像里已有）：

```bash
sudo apt install -y \
  ros-$ROS_DISTRO-cv-bridge \
  ros-$ROS_DISTRO-vision-opencv \
  python3-opencv python3-yaml python3-numpy
```

Python 侧（在 `traffic_detection/` 目录下）：

```bash
python3 -m pip install --user -r requirements.txt
# 如果系统 python 有 PEP 668 限制，优先用 venv：
#   python3 -m venv --system-site-packages ~/.venvs/det
#   source ~/.venvs/det/bin/activate
#   pip install -r requirements.txt
```

检查：

```bash
python3 -c "import openvino, yaml, cv2, numpy; print('deps ok')"
```

### 2.3 确认相机话题

```bash
ros2 topic list | grep -i image
ros2 topic hz /camera/camera/color/image_raw
```

如果不是这个相机话题，改 `config/config.yaml` 的 `camera.topic`，
或者启动时加 `--image-topic`。

### 2.4 先离线自检（不启动 ROS）

```bash
cd ~/ros2_ws/src/EE211_project/traffic_detection
python3 run.py --self-test --image /path/to/red_light.jpg --save /tmp/out.jpg
```

会打印模型输入尺寸、letterbox 参数、检测框、耗时。确认模型能加载、能出框，再上 ROS。

### 2.5 启动节点

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros2_ws/src/EE211_project/traffic_detection
python3 run.py
# 或
bash scripts/start.sh
```

看到这些日志就对了：

```
class_names      : {0: 'red_light', 1: 'green_light', 2: 'stop_sign'}
model input      : 640x640, device=CPU
state topic      : /traffic_detection/state (std_msgs/Int32)
```

另开终端验证：

```bash
ros2 topic echo /traffic_detection/state
ros2 topic hz   /traffic_detection/state     # 约 2 Hz（period=0.5）
ros2 topic echo /traffic_detection/debug     # 看框和耗时
```

> 启动脚本不会自动 `source` ROS——机器人上通常已经在 `.bashrc` 里 source 了。
> 如果没有，先手动 source，或在 `scripts/start.sh` 里加一行。

---

## 3. 参数怎么改（重点）

### 3.1 只改 `config/config.yaml`

最常用的是这 6 个：

| 参数 | 默认 | 作用 | 候选 |
|---|---|---|---|
| `detection.period_sec` | 0.5 | 每多少秒检测一次 | 0.3 / 0.5 / 1.0 |
| `detection.confidence_threshold` | 0.50 | 低于此值的框丢掉 | 0.35 / 0.45 / 0.50 / 0.60 |
| `decision.window_size` | 3 | 投票窗口（最近几次） | 1 / 3 / 5 |
| `decision.min_red_frames` | 1 | 窗口里几次红灯才输出 2 | 1 / 2 |
| `decision.min_stop_frames` | 1 | 窗口里几次 stop 才输出 3 | 1 / 2 |
| `decision.min_green_frames` | 2 | 窗口里几次绿灯才输出 1 | 1 / 2 / 3 |

其余：

| 参数 | 说明 |
|---|---|
| `model.path` | IR 目录或 `.xml` 文件；相对本文件夹根目录 |
| `model.device` | `CPU` / `GPU` / `AUTO`；核显可试 `GPU` |
| `model.num_threads` | OpenVINO 线程数；和 SLAM 抢 CPU 时保持 2 |
| `model.performance_hint` | `LATENCY` / `THROUGHPUT` |
| `camera.topic` | 相机图像话题 |
| `camera.qos` | `sensor_data`（推荐）/ `reliable` |
| `camera.frame_timeout_sec` | 多久没新图就发 0 并告警 |
| `detection.nms_iou_threshold` | 0.45，一般不用改 |
| `detection.max_detections` | 每帧最多保留框数 |
| `detection.publish_annotated` | 是否发画框图；调试开，演示关 |
| `decision.any_red_priority` | 有红灯就停（即使绿灯置信度更高） |
| `decision.any_stop_priority` | 有 stop sign 就停 |
| `topics.state` | 状态话题名 |
| `topics.state_type` | `int32` / `int8` |
| `logging.heartbeat_sec` | 心跳日志间隔 |

### 3.2 用 preset 快速试参数

`config.yaml` 里已经放了 5 组候选（不是实测最优，旧仓库没给最优值）：

| preset | conf | period | window | red/stop/green 票数 | 设计意图 |
|---|---|---|---|---|---|
| `legacy` | 0.50 | 0.5 | 1 | 1/1/1 | 复刻旧 `inference_nuc.py`，几乎不滤波 |
| `sensitive` | 0.35 | 0.5 | 5 | 1/1/2 | 宁愿误停，不漏检（远/小目标） |
| `balanced` | 0.50 | 0.5 | 3 | 1/1/2 | 默认 |
| `strict` | 0.60 | 0.5 | 5 | 2/2/3 | 误检多/光照差，反应慢约 1 秒 |
| `fast` | 0.45 | 0.3 | 2 | 1/1/1 | 延迟优先，CPU 高 |

切换方式（优先级：命令行 > YAML 的 `preset:` > custom）：

```bash
python3 run.py --list-presets
python3 run.py --preset strict
python3 run.py --preset custom          # 完全用 config.yaml 里 detection/decision 的数值
python3 run.py --show-config            # 打印合并后的最终配置，确认到底加载了什么
```

临时改单个参数（不改文件）：

```bash
python3 run.py --conf 0.4 --period 0.5
python3 run.py --device GPU --annotated
```

### 3.3 代码里改哪里

| 想改什么 | 改哪里 |
|---|---|
| 阈值、频率、投票窗口 | `config/config.yaml`（推荐） |
| 0/1/2/3 的含义 | `traffic_detection/protocol.py` 顶部常量 |
| 新增/修改类别名映射 | `traffic_detection/protocol.py: class_name_to_code()` |
| 状态话题名 / 消息类型 | `config.yaml` 的 `topics`；`ros_node.py: STATE_MSG_TYPES` 增加新类型 |
| 相机话题 / QoS | `config.yaml` 的 `camera` |
| 换模型 | `config.yaml` 的 `model.path`（只支持 OpenVINO IR） |
| 决策优先级 | `config.yaml` 的 `decision.any_red_priority / any_stop_priority` |
| 启动方式 | `run.py` / `scripts/start.sh` |

**不要**去 `decision.py` 里改阈值——那里只是执行 `config` 传来的数字。

---

## 4. 参数实验建议

旧仓库没有给出"最优参数"，所以这里给的是**候选**。建议这样试：

1. 固定一个场景（红灯、绿灯、stop sign 各在 2 m / 3 m / 5 m，室内灯光）。
2. 每个 preset 跑 2 分钟，记录：
   - 红灯是否稳定输出 2；
   - 绿灯时会不会误输出 2（误停）；
   - stop sign 是否稳定输出 3；
   - `debug` 里的 `inference_ms`、`frame_age_ms`；
   - 从画面出现红灯到 state 变 2 的时间（可用录屏数帧）。
3. 填一张表：

| preset | 红灯检出 | 绿灯误停 | stop 检出 | 平均推理 ms | 备注 |
|---|---|---|---|---|---|
| legacy | | | | | |
| sensitive | | | | | |
| balanced | | | | | |
| strict | | | | | |
| fast | | | | | |

经验判断：

- **漏检红灯** → 降 `confidence_threshold`（0.35~0.45），或缩短 `period_sec`。
- **绿灯被误停** → 提高 `min_red_frames`，或提高阈值，或检查是不是把远处红灯/反光检成了红灯。
- **状态抖动** → 增大 `window_size`，或提高 `min_green_frames`。
- **停车太晚** → 缩短 `period_sec`，并让导航提前减速（见第 5 节）。

---

## 5. 和导航对接

### 5.1 订阅示例

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


class TrafficListener(Node):
    def __init__(self):
        super().__init__("traffic_listener")
        self.subscription = self.create_subscription(
            Int32, "/traffic_detection/state", self.on_state, 10
        )

    def on_state(self, msg):
        code = int(msg.data)  # 0=negative 1=green 2=red 3=stop_sign
        if code in (2, 3):
            ...  # 取消/暂停导航
        elif code == 1:
            ...  # 允许继续
        else:
            ...  # 视野里没有目标：按"无限制"处理，但要自己加超时


def main():
    rclpy.init()
    rclpy.spin(TrafficListener())
    rclpy.shutdown()
```

完整可运行的版本见 `examples/subscribe_state.py`。

### 5.2 语义（很重要）

- **0 不等于"安全"**：它只表示"这一帧没看到红绿灯/停止牌"。漏检也会是 0。
- **2/3 一定要求停车**；**1 表示看到绿灯**。
- 检测节点每 0.5 秒都会发一次（即使状态没变），可以当作心跳；
  如果超过 1 秒收不到，导航应该按自己的策略处理（建议保持/停车）。
- 检测节点只负责"看到什么"，**不负责"停多久"**。

### 5.3 stop sign 必须由导航做"一次性消费"

检测节点在 stop sign 还在视野里时会持续发 3。如果导航只是"收到 3 就停"，
车会永远停在牌子前。推荐逻辑：

```python
# 导航侧伪代码
if code == 3:
    if not self.seen_stop:
        self.stop_until = now + 3.0   # 停 3 秒
        self.seen_stop = True
    if now < self.stop_until:
        STOP
    else:
        GO                            # 停够 3 秒，即使还看得见也走
elif code != 3:
    self.seen_stop = False            # 牌子离开视野后重新武装
```

红灯不需要这个逻辑：红灯变绿后检测结果会变成 1，导航恢复即可。
但如果你们希望"红灯后必须看到绿灯才走"，也可以要求 `code == 1` 才恢复，
避免红灯移出视野后变成 0 被误当成"可以走"。

---

## 6. 自检与测试

### 6.1 单图自检（不需要 ROS）

```bash
python3 run.py --self-test --image test.jpg --save /tmp/annotated.jpg
```

输出示例：

```json
{
  "image_shape": [1280, 720],
  "model": ".../models/best_openvino_model",
  "model_input": [640, 640],
  "latency_ms": 42.3,
  "letterbox": {"scale": 0.5, "pad_w": 0, "pad_h": 140},
  "raw_code": 2,
  "raw_name": "red",
  "detections": [
    {"class_name": "red_light", "confidence": 0.87, "code": 2, "bbox": [540, 310, 740, 410]}
  ]
}
```

### 6.2 单元测试（不需要 ROS / 模型）

```bash
cd traffic_detection
python3 -m unittest discover -s tests -v
```

覆盖：letterbox 反变换、坐标裁剪、置信度过滤、分类别 NMS、投票窗口、优先级。

---

## 7. 关于模型

- 本模块只支持 **OpenVINO IR**（`best.xml` + `best.bin`），因为 NUC 上用 CPU 推理最快，
  而且不需要装 PyTorch（省下几百 MB 和启动时间）。
- 旧仓库的 `best10.pt / best14.pt / best9.pt / best1218.pt / best_V8m.pt` 是训练权重，
  仓库**没有说明哪个最优**，也没有说明部署的 IR 是从哪个 `.pt` 导出的。
- 想试其它权重，请先导出 IR，再把 `model.path` 指过去：

```bash
yolo export model=best1218.pt format=openvino imgsz=640 half=False
# 生成的目录里应有 best.xml / best.bin / metadata.yaml
```

- 换模型后确认 `metadata.yaml` 的 `names` 仍然是 `red_light/green_light/stop_sign`；
  即使名字不同，`protocol.class_name_to_code()` 也会按 red/green/stop 子串匹配。

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `ModuleNotFoundError: openvino` | 没装 / 装到了别的 Python | `python3 -m pip install --user openvino`；确认 `which python3` |
| `ModuleNotFoundError: yaml` | 缺 PyYAML | `sudo apt install python3-yaml` |
| `模型文件不存在` / `目录里没有 .xml` | `model.path` 不对 | 用 `--show-config` 看解析后的绝对路径 |
| 节点启动但一直 `0` | 没图 / 阈值太高 / 相机没对焦 | `ros2 topic hz`；`--annotated` 看画面；`--conf 0.35` |
| 收不到图像 | 话题名或 QoS 不匹配 | 改 `camera.topic`；`ros2 topic info -v` 看 QoS |
| `cv_bridge` 报 NumPy ABI 错误 | pip 把 numpy 升到 2.x | `pip install "numpy<2"` |
| 状态频繁跳变 | 窗口太小/阈值太低 | 换 `strict` preset，或增大 `window_size` |
| CPU 占用高 | 标注图、线程数、频率 | `--no-annotated`；`num_threads: 2`；`--period 1.0` |
| 红灯停得太晚 | 2 Hz + 推理延迟 | `--period 0.3`；导航提前减速；相机提前对准 |
| `GPU` 启动失败 | 没有核显/驱动 | 保持 `device: CPU` |

---

## 9. 已知限制

- **2 Hz 不是实时**：最坏情况 0.5 s 才更新一次，加上推理 30~100 ms。
  0.3 m/s 的车速下大约 15~20 cm 的额外行程，导航要提前减速。
- **0 = 没看到**，不是"安全"；漏检红灯也会是 0。
- 模型只有 3 类，没有黄灯；类别名以 `metadata.yaml` 为准。
- 没有距离估计、没有 ROI、没有跟踪；远处小目标可能不稳定。
- 不是 ROS 2 包（没有 `package.xml`），不能 `ros2 run`；
  这样设计是为了"拷贝即用"，不需要 colcon build。需要的话可以再加。
- 只在 Windows 上跑过单元测试；ROS 节点和 OpenVINO 推理需要在机器人上按第 2 节验证。

---

## 10. 来源

- 模型与检测思路来自旧仓库 `detection/`（YOLOv8 + OpenVINO）。
- 模型由 Ultralytics YOLOv8 训练/导出，遵循其 AGPL-3.0 许可；
  OpenVINO 为 Intel 的推理运行时。
