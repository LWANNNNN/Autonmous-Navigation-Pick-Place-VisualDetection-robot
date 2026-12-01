"""命令行入口：解析参数 -> 加载配置 -> 启动 ROS 节点或离线自检。"""

from __future__ import annotations

import argparse
import json
from typing import Optional, Sequence

from .config import (
    ConfigError,
    apply_overrides,
    list_presets,
    load_config,
    to_dict,
)
from .engine import EngineError


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="traffic_detection",
        description="红绿灯 / stop sign 检测：每 0.5 秒输出 0/1/2/3",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--config", default=None, help="YAML 配置文件路径")
    parser.add_argument("--preset", default=None, help="覆盖 YAML 里的 preset（custom 表示不套预设）")
    parser.add_argument("--list-presets", action="store_true", help="列出所有预设后退出")
    parser.add_argument("--show-config", action="store_true", help="打印合并后的配置后退出")

    parser.add_argument("--self-test", action="store_true", help="不启动 ROS，只对一张图做推理")
    parser.add_argument("--image", default=None, help="self-test 用的图片路径")
    parser.add_argument("--save", default=None, help="self-test 标注图保存路径")

    parser.add_argument("--image-topic", default=None, help="覆盖相机话题")
    parser.add_argument("--state-topic", default=None, help="覆盖输出状态话题")
    parser.add_argument("--state-type", choices=("int32", "int8"), default=None, help="状态消息类型")
    parser.add_argument("--period", type=float, default=None, help="检测间隔（秒）")
    parser.add_argument("--conf", type=float, default=None, help="置信度阈值")
    parser.add_argument("--device", default=None, help="OpenVINO 设备：CPU / GPU / AUTO")
    parser.add_argument("--annotated", dest="annotated", action="store_true", help="发布标注图")
    parser.add_argument("--no-annotated", dest="annotated", action="store_false", help="不发布标注图")
    parser.set_defaults(annotated=None)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    try:
        if args.list_presets:
            names = list_presets(args.config)
            print("可用预设：")
            for name in names:
                print(f"  - {name}")
            print("  - custom（完全使用 config.yaml 里 detection / decision 的原值）")
            return 0

        cfg = load_config(args.config, preset=args.preset)
        apply_overrides(
            cfg,
            image_topic=args.image_topic,
            state_topic=args.state_topic,
            state_type=args.state_type,
            period_sec=args.period,
            confidence_threshold=args.conf,
            device=args.device,
            publish_annotated=args.annotated,
        )

        if args.show_config:
            print(json.dumps(to_dict(cfg), ensure_ascii=False, indent=2))
            return 0

        if args.self_test:
            from .selftest import run_self_test

            return run_self_test(cfg, image_path=args.image, save_path=args.save)

        from .ros_node import run_node

        return run_node(cfg)

    except ConfigError as exc:
        print(f"[配置错误] {exc}")
        return 2
    except EngineError as exc:
        print(f"[模型错误] {exc}")
        return 2
    except ImportError as exc:
        print(f"[依赖错误] {exc}")
        print("请确认已经 source ROS 2 环境，并安装 openvino / opencv / PyYAML。")
        return 2
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
