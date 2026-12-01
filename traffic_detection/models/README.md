# 模型说明

本目录只放**部署用**的 OpenVINO IR：

```
best_openvino_model/
├── best.xml        # 网络结构
├── best.bin        # 权重（FP32）
└── metadata.yaml   # 3 类：red_light / green_light / stop_sign
```

- 输入：`1 x 3 x 640 x 640`，FP32，RGB，`/255` 归一化
- 输出：`1 x 7 x 8400`，前 4 个是 `cx,cy,w,h`，后 3 个是类别概率
- 没有内嵌 NMS，后处理在 `traffic_detection/postprocess.py`

## 为什么不放 .pt

旧仓库的 5 个 `.pt` 是训练权重：

```
best10.pt  best14.pt  best9.pt  best1218.pt  best_V8m.pt
```

它们需要 `ultralytics` + `torch`（约 2 GB），而且仓库没有说明哪个是最优、
也没有说明当前 IR 是从哪个 `.pt` 导出的。为了在 NUC 上省 CPU/内存，
这里只保留 IR。想试其它权重时，先在开发机上导出：

```bash
yolo export model=best1218.pt format=openvino imgsz=640 half=False
```

导出时保持 `nms=False`（默认）。如果导出时加了 `nms=True`，模型输出会变成
"已经过 NMS 的框"，和本模块的解码逻辑不兼容。

把生成的目录（含 `best.xml` / `best.bin` / `metadata.yaml`）放到本目录下，
然后改 `config/config.yaml`：

```yaml
model:
  path: models/<新目录名>
```

或者启动时：

```bash
python3 run.py --self-test --image test.jpg   # 先验证能加载
```

导出的模型如果不是 3 类，`protocol.class_name_to_code()` 仍会按类别名里的
red / green / stop 子串映射；如果类别名完全不同，改那个函数即可。
