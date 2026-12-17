# LIMO 实车实验 · 2026 年 12 月 9 日

[打开 PDF 报告](docs/LIMO-report.pdf) · [轨迹回放](media/route.mp4) · [RGB-D 初测](media/rgbd.mp4) · [多帧融合图](data/fusion-map.png) · [分段坐标](data/fusion-stages.csv)

下载后用浏览器打开 [index.html](index.html)，请保留附件的目录结构。网页和 PDF 均按工作日志、识别与地图定位、导航与自主探索三部分组织。

## 资料索引

- docs/LIMO-report.pdf 为十八页报告（第 2–6 页为工作日志，第 7–11 页为识别，第 12–18 页为导航），网页包含同一正文及本地附件链接。
- media/route.mp4 为 38 秒的轨迹回放，使用最终地图作为固定背景，蓝线根据 data/trajectory.csv 绘制。记录约从 21:12:57 至 21:18:59，起步前的位移未完整记录。右侧照片为阶段示意，红圈从首次关联观测起展示最终坐标。两张全景照片为现场提供的 site.jpg 与 reverse.jpg。
- media/rgbd.mp4 为 20 秒的初测回放。原始 RGB 和毫米深度图在 data/bench 下按编号配对。capture.json 保存采集记录，results.json 保存模型输出，data/detections.csv 列出每帧最佳检测框和时间戳。回放等间隔显示，彩色与深度两幅图保持各自的原生几何关系。
- data/map 下的 map.pgm 与 map.yaml 配套使用。annotated.svg 包含目标标注，targets.json 保存融合结果。media/maze.png 为局部轨迹图。静止试验的 data/stationary.json 使用另一地图会话。
- data/trajectory.csv 中 unix_s 为秒，x_m 和 y_m 为 map 系位置，yaw_rad 为航向角，最后两列为订阅期间累计消息数及框数。图像检测、有效三维观测和关联到目标的次数分别统计。
- ../../robot/ros1 为 PR #4 在 a1cfb94 的 ROS 包快照。../../robot/README.md 记录实车部署要求。本仓库的 [识别部署目录](../../perception/) 包含桥接源码、[实测 ONNX 模型](../../perception/models/coke_yolo11n.onnx)和[原始 PT 权重](../../perception/models/coke_yolo11n.pt)。厂商驱动由车载环境提供。实测补设的两个目标使用当时地图坐标，换场或重新建图后需要重新选点。

## 离线复算

在解压后的目录内使用装有 NumPy 和 OpenCV 的 Python 3 环境执行以下命令，无需连接小车。

```sh
python3 code/check_results.py
PYTHONPATH=../../robot/ros1/limo_maze_ros1/src python3 -m unittest discover -s ../../robot/ros1/limo_maze_ros1/test -p 'test_*.py'
```

预期初测检出 60/60，最高分中位数约 0.834。地图记录 123 次有效变换，目标 1 命中 122 次。脚本读取已有识别和融合结果，独立复算分数及地图覆盖统计。起点按 map 的 (0, 0) 取格，四邻域连通自由区约 3.78 平方米，其中 6 个自由格紧邻未知区。以障碍格中心距离 0.21 m 为阈值做八邻域复核，共 485 格，其中未知 0 格。此项为离线几何统计，实际前沿规划器另有方形净空与到点约束。

[小组项目的原始代码改动](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/pull/4)
