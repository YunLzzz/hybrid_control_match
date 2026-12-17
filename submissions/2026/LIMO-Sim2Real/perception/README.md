# 可乐罐检测 · YOLO11n 与 ROS 桥接

本目录整理自小组的「LIMO 易拉罐识别部署」源码，保留推理、预览、模型转换、ROS 桥和原始离线验证记录。**公开内容不含权重、训练集或原始训练录像。** 本次整理增加了缺少权重时的报错和 LIMO 接线示例，检测与桥接算法沿用组内版本。

## 准备权重和环境

从组内或其他获授权的来源取得文件，自行在本目录下创建 `models/`。日常推理只需要 ONNX。原 PT 仅在对照或重新导出时需要。

| 本地相对路径 | 用途 | SHA-256 |
| --- | --- | --- |
| `models/coke_yolo11n.onnx` | CPU 推理 | `c4a04420560d8beaa84c82208561b9ffa74e0d9901a700e30905b119921ddc63` |
| `models/coke_yolo11n.pt` | 原始检查点 | `6fd0e2846e1a8cc5afd7ef0cdfbbd8017d7f482aaa168acf48045e086c6116a2` |

以下命令在本目录运行，使用独立的 Python 3 环境，例如 Python 3.11。将 `sample.jpg` 换成自己的测试图。若已有两份权重，可用 `shasum -a 256 -c MODEL_SHA256SUMS.txt` 同时校验。

```sh
shasum -a 256 models/coke_yolo11n.onnx
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python preview.py --image sample.jpg --output preview.jpg
```

[detector.py](detector.py) 使用 NumPy、OpenCV 和 ONNX Runtime 的 CPU 后端，输入长边缩放至 640 px，按 32 的倍数补边。模型需输出单类原始张量 `[1, 5, N]`，类别为 `coke_can`，默认置信度阈值 0.50，非极大值抑制的 IoU 阈值为 0.70。[export_onnx.py](export_onnx.py) 另需安装 Ultralytics、PyTorch 和 ONNX，仅从可信 PT 导出动态尺寸、opset 13、未内置 NMS 的模型。重新导出可能覆盖同名文件，不同工具版本生成的散列值也可能不同。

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
