"""OpenVINO 推理引擎。

只负责：找模型 -> 编译 -> 吃 NCHW float32 -> 吐原始输出张量。
预处理/后处理都在别的模块，方便单独测试。
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Tuple

import numpy as np


class EngineError(RuntimeError):
    """模型加载/推理失败。"""


def _import_core():
    """兼容新旧 OpenVINO 命名空间。"""
    try:
        from openvino import Core  # OpenVINO >= 2024 推荐写法
    except ImportError:
        try:
            from openvino.runtime import Core  # 旧版本
        except ImportError as exc:  # pragma: no cover
            raise EngineError(
                "没有找到 openvino。请在机器人上安装：python3 -m pip install openvino"
            ) from exc
    return Core


class OpenVINOEngine:
    def __init__(
        self,
        model_path: Path,
        device: str = "CPU",
        num_threads: int = 2,
        performance_hint: str = "LATENCY",
    ) -> None:
        Core = _import_core()
        self.model_path = Path(model_path)
        self.xml_path = self._resolve_xml(self.model_path)

        self.core = Core()
        try:
            model = self.core.read_model(str(self.xml_path))
        except Exception as exc:
            raise EngineError(f"读取模型失败（{self.xml_path}）: {exc}") from exc

        properties: Dict[str, str] = {}
        if num_threads and int(num_threads) > 0:
            properties["INFERENCE_NUM_THREADS"] = str(int(num_threads))
        if performance_hint:
            properties["PERFORMANCE_HINT"] = str(performance_hint)

        self.device = str(device)
        self.compiled_model = self._compile(model, self.device, properties)

        self.input_layer = self.compiled_model.input(0)
        self.output_layer = self.compiled_model.output(0)

        shape = list(self.input_layer.shape)
        if len(shape) != 4:
            raise EngineError(f"模型输入不是 4 维 NCHW: {shape}")
        if not all(isinstance(dim, (int, np.integer)) and int(dim) > 0 for dim in shape):
            raise EngineError(
                f"模型输入是动态 shape({shape})，当前代码只支持固定输入（如 1x3x640x640）"
            )
        self.input_h = int(shape[2])
        self.input_w = int(shape[3])

    # ------------------------------------------------------------------
    @staticmethod
    def _resolve_xml(model_path: Path) -> Path:
        """允许 model.path 指向：目录 / .xml 文件。"""
        if model_path.is_dir():
            preferred = model_path / "best.xml"
            if preferred.exists():
                return preferred
            xmls = sorted(model_path.glob("*.xml"))
            if not xmls:
                raise EngineError(f"目录里没有 .xml 模型: {model_path}")
            if len(xmls) > 1:
                raise EngineError(
                    f"目录里有多个 .xml，请把 model.path 指向具体文件: {[p.name for p in xmls]}"
                )
            return xmls[0]

        if model_path.suffix.lower() == ".xml":
            if not model_path.exists():
                raise EngineError(f"模型文件不存在: {model_path}")
            return model_path

        if model_path.suffix.lower() == ".pt":
            raise EngineError(
                "model.path 指向的是 .pt 训练权重，本模块用 OpenVINO IR 推理。\n"
                "请先用 Ultralytics 导出 IR，例如：\n"
                "  yolo export model=best1218.pt format=openvino imgsz=640 half=False\n"
                "然后把导出的目录路径填到 config.yaml 的 model.path。"
            )

        raise EngineError(f"不认识的模型路径: {model_path}（应为目录或 .xml 文件）")

    def _compile(self, model, device: str, properties: Dict[str, str]):
        try:
            return self.core.compile_model(model, device, properties)
        except Exception as first_exc:
            # 某些设备不支持 PERFORMANCE_HINT / 线程数，退回默认配置再试一次
            if properties:
                try:
                    return self.core.compile_model(model, device)
                except Exception:
                    pass
            raise EngineError(
                f"编译模型失败（device={device}, model={self.xml_path}）: {first_exc}"
            ) from first_exc

    # ------------------------------------------------------------------
    @property
    def input_size(self) -> Tuple[int, int]:
        """(height, width)"""
        return self.input_h, self.input_w

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """tensor: [1,3,H,W] float32。返回模型原始输出。"""
        result = self.compiled_model([tensor])
        return np.asarray(result[self.output_layer])
