# ONNX 稠密深度模型（仓库不随库分发权重）

`src/vision_3d_mapper_node.py` 的 ONNX 模式（模式 B）需要用户在本地准备 `.onnx` 模型文件。**本仓库不提交模型权重**，`.gitignore` 已忽略 `models/*.onnx`，避免仓库膨胀与许可证/来源不明权重入库。

## 推荐模型文件与契约

| 推荐本地文件名 | 输入尺寸/预处理 | 默认输出语义 | 说明 |
| :--- | :--- | :--- | :--- |
| `models/depth_anything_v2_vits.onnx` | `256×256` RGB，ImageNet mean/std | `inverse_depth`（值越大越近） | Depth Anything V2 ViT-S 小模型，适合 CPU 实时演示 |
| `models/midas_v21_small_256.onnx` | `256×256` RGB，ImageNet mean/std | `inverse_depth`（值越大越近） | MiDaS small 256 ONNX，通用室内深度 |

模型可从官方仓库按其导出脚本获取/导出（如 Depth Anything V2、MiDaS 官方仓库），**导出方式不同会得到不同的 ONNX 图与 SHA-256**。仓库不预填未经验证的哈希；请对你自己下载/导出的权重执行一次校验并固定哈希。

## 使用步骤

1. 将模型放到 `models/`（文件名任意，但推荐使用上表名称）：

   ```bash
   # 示例：本地已下载权重
   ls -lh models/depth_anything_v2_vits.onnx
   ```

2. 运行独立契约校验工具（校验 `.onnx` 后缀/非空、打印 SHA-256，并做一次合成推理检查输出语义）：

   ```bash
   python3 tools/verify_depth_model.py \
     --model models/depth_anything_v2_vits.onnx \
     --input-width 256 --input-height 256 --output-kind inverse_depth
   ```

   首次运行会打印实测 SHA-256。把它记录到部署清单，或复制到 [`models/onnx_manifest.example.json`](./onnx_manifest.example.json) 的副本中，并在后续运行中固定校验：

   ```bash
   python3 tools/verify_depth_model.py \
     --model models/depth_anything_v2_vits.onnx \
     --expected-sha256 <填入上一步打印的 64 位 sha256> \
     --output-kind inverse_depth
   ```

3. 启动实时建图节点时使用同一契约：

   ```bash
   python3 src/vision_3d_mapper_node.py \
     --depth-model models/depth_anything_v2_vits.onnx \
     --depth-input-width 256 --depth-input-height 256 \
     --depth-output-kind inverse_depth \
     --depth-expected-sha256 <你的 sha256> \
     --save-ply mapping/my_room_dense.ply
   ```

## 语义不匹配时怎么办

- 若模型输出是**相对深度**（值越大越远）而不是逆深度，请把 `--depth-output-kind` 与节点参数 `depth_output_kind` 设为 `relative_depth`，不要继续用 `inverse_depth`；
- 若模型输入不是 `256×256`，请用 `--depth-input-width/--depth-input-height`（节点参数 `depth_input_width/depth_input_height`）对齐；
- 归一化方式固定为 ImageNet mean/std（`[0.485,0.456,0.406]` / `[0.229,0.224,0.225]`）；若你的导出模型要求 0~1 原始输入或其它均值方差，需要先在导出/转换阶段对齐，或修改节点预处理后再用 `tools/verify_depth_model.py` 复测；
- 输出含大量 NaN/0/负值/常数图时，节点会在 `_on_map_tick` 中拒绝该帧并告警，不会刷新地面标定 TTL，也不会把坏尺度写入点云。

## 文件

- [`onnx_manifest.example.json`](./onnx_manifest.example.json)：部署清单模板（复制为 `models/onnx_manifest.json` 使用；`sha256` 填入校验工具打印的值；不要把权重文件提交到 git）。
- [`../tools/verify_depth_model.py`](../tools/verify_depth_model.py)：离线契约校验脚本（纯 stdlib 校验文件/哈希；推理检查需要 `opencv-python` 与 `numpy`）。