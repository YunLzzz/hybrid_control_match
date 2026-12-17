# 可乐罐检测 · YOLO11n 与 ROS 桥接

实车使用 ONNX Runtime 在电脑 CPU 上检测红色可乐罐，再将二维检测框和原图的时间戳一起送回车载 ROS。下载仓库即可用随附的实拍图复现检测，无需相机或 ROS。识别包还保留了 PT 检查点、导出脚本和两端的通信配置。

## 选择模型

| 文件 | 用途 | 字节数 |
| --- | --- | ---: |
| [coke_yolo11n.onnx](models/coke_yolo11n.onnx) · [直接下载](https://raw.githubusercontent.com/YunLzzz/hybrid_control_match/master/submissions/2026/LIMO-Sim2Real/perception/models/coke_yolo11n.onnx) | 实车部署版，图片、视频和 HTTP 推理默认加载此文件 | 10,421,468 |
| [coke_yolo11n.pt](models/coke_yolo11n.pt) · [直接下载](https://raw.githubusercontent.com/YunLzzz/hybrid_control_match/master/submissions/2026/LIMO-Sim2Real/perception/models/coke_yolo11n.pt) | 组内训练的原始检查点，用于模型对照或重新导出 | 5,426,394 |

两个文件都放在本目录的 `models/` 下。只做推理时保留 ONNX 即可。完整仓库可在本目录执行 `shasum -a 256 -c MODEL_SHA256SUMS.txt`，Linux 也可用 `sha256sum -c MODEL_SHA256SUMS.txt`。[校验清单](MODEL_SHA256SUMS.txt)对应实测时保存的原文件。

两份权重的元数据均标注 **AGPL-3.0**，详见[模型许可文本](AGPL-3.0.txt)与 [Ultralytics 源码](https://github.com/ultralytics/ultralytics/tree/v8.3.200)。本次公开包括模型及部署代码，训练集和原始训练录像未随仓库分发。

## 在电脑上复现实拍检测

进入 `submissions/2026/LIMO-Sim2Real/perception/`，使用 Python 3.11。以下命令适用于 macOS 或 Linux。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python preview.py --image ../reports/2026-12-09/data/bench/000.jpg --output preview.jpg
python check_bench.py
```

第一条推理命令读入[第 0 帧彩色图](../reports/2026-12-09/data/bench/000.jpg)，输出带检测框的 `preview.jpg` 和一条记录。类别为 `coke_can`，置信度约 0.8374，框坐标约为 `[345, 308, 439, 480]`，依次表示左、上、右、下边界，单位为像素。替换 `--image` 后可测试自己的照片，视频可用 `python preview.py --video input.mp4 --output annotated.mp4`。

[check_bench.py](check_bench.py) 会将[静止初测的 60 张彩色图](../reports/2026-12-09/data/bench/)逐张送入模型，对照[原始输出](../reports/2026-12-09/data/bench/results.json)检查框数、类别、坐标与置信度。本次复核每帧得到一个框，置信度中位数为 0.834264。为兼容不同 CPU 环境的数值差异，检查允许坐标最大偏差 1 px、置信度最大偏差 0.001。对照数据来自当时的模型输出，只用于检查推理结果能否重现。

## 推理与导出

[detector.py](detector.py) 将输入长边缩放到 640 px，短边补齐到 32 的倍数。模型输出单类别张量 `[1, 5, N]`，每个候选包含中心坐标、宽、高和置信度。程序先保留分数大于 0.50 的候选，再以 0.70 的 IoU 阈值进行非极大值抑制，最后去除补边并还原到原图坐标。

需要从 PT 重新导出时，在独立副本中安装 Ultralytics、PyTorch 和 ONNX，再运行 [export_onnx.py](export_onnx.py)。脚本使用动态尺寸、opset 13，保留后处理在模型外执行。导出会写入同名 ONNX 路径，工具版本差异可能改变文件摘要。只加载来源可信且校验通过的 PT 文件。

## 如何衔接车载 ROS

实测由电脑端 [serve.py](serve.py) 在本机回环端口 18765 提供推理，车载 [ros_bridge.py](ros_bridge.py) 通过已配置的本地端口转发访问服务。两端分开部署时需自行准备连通方式。也可以在同一台能访问 ROS 话题的电脑上分两个终端运行，无需对外开放服务。

```sh
# 终端一，使用上面的推理环境
python serve.py --port 18765

# 终端二，加载已有 ROS 1 环境并确认相机话题后运行
python ros_bridge.py --ros 1 --config ros_config.limo.example.json
```

桥接端使用与 ROS 匹配的解释器和 `rospy`、`cv_bridge`、`tf2_ros`、`sensor_msgs`、`geometry_msgs`、`std_msgs`、OpenCV、NumPy。实车 Melodic 使用 Python 2.7，推理端依赖只装在 Python 3 环境。[LIMO 示例](ros_config.limo.example.json) 覆盖[通用配置](ros_config.example.json)的 RGB 话题与端口。服务和通用配置默认均为 8765，需保持两端端口一致。

桥接订阅 `/camera/color/image_raw`，将检测框连同原始图像时间戳发布到 `/coke_can/detections`。本车的彩色图与原始深度图未对齐，因此关闭桥接内的可选深度分支。由 [can_mapper.py](../robot/ros1/limo_maze_ros1/scripts/can_mapper.py) 同时接入 `/camera/depth/image_raw` 和两路 `camera_info`，配准后再交给[地图标注模块](../robot/)。

## 证据和来源

[verification.json](verification.json) 是部署前的组内记录。同一房间的 15 帧含 13 个目标，按置信度 0.50、评估 IoU 0.50，ONNX 检测正确 11 个、误检 0 个、漏检 2 个。JPEG 质量 95 重编码后计数相同，ONNX 与 PT 框坐标最大差约 2.15 px。去掉首帧的 CPU 推理耗时中位数为 49.5 ms，未计入车端传输与地图处理。该记录仅覆盖本地 HTTP 回环和模拟深度等检查，实车结果见[12 月 9 日实验](../reports/2026-12-09/)及[12 月 16 日复核](../experiments/2026-12-16/)。

按组内模型来源记录，`coke_yolo11n.pt` 是 2026 年 11 月 18 日对照实验中 `baseline_5090.pt` 的原样副本。模型底座和导出工具来自 [Ultralytics YOLO11n](https://github.com/ultralytics/ultralytics)，训练曾使用 [Packt 教材饮料样本](https://www.packtpub.com/en-us/product/advanced-deep-learning-with-tensorflow-2-and-keras-second-edition-9781838821654/chapter/object-detection-11/section/11-ssd-model-training-ch11lvl1sec80)、[TACO](https://github.com/pedropro/TACO) 的部分干扰样本及自采数据。使用或分发前请分别核对模型、工具和素材的授权范围。
