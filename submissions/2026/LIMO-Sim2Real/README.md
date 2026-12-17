# LIMO 实车探索与可乐罐定位

2026 年混杂控制系统课程项目。我们让四轮差速 LIMO 在未知迷宫中边走边建图，用彩色相机识别可乐罐，再将罐体位置标到同一张地图上。

**[赛场回放 · 28 秒](experiments/2026-12-16/replay.mp4)　[交互监控台](dashboard/)　[实车实验报告 · PDF](reports/2026-12-09/docs/LIMO-report.pdf)　[四份期末汇报](presentations/)**

![12 月 16 日赛场轨迹与两处经复核的罐体标注](experiments/2026-12-16/trajectory.png)

## 赛场结果

12 月 16 日，小车起步时位于未观测栅格，我们补发了一个起步点。随后探索器自动选出 16 个观测点，全部 17 个点均由 `move_base` 规划并到达。原始输出有 3 个候选，复核排除 1 个场外误报，保留 **2 个场内可乐罐**。停车时仍有 41 个前沿格，尚未验证全场覆盖。

| 课程材料 | 文件 | 核对方式 |
| --- | --- | --- |
| 栅格地图 | [map.png](experiments/2026-12-16/map.png) · [map.yaml](experiments/2026-12-16/map.yaml) | 每格 5 cm，PNG 与[原始 PGM](experiments/2026-12-16/raw/map.pgm)像素一致 |
| 目标数量与坐标 | [targets.txt](experiments/2026-12-16/targets.txt) · [coordinates.csv](experiments/2026-12-16/coordinates.csv) · [带标注地图](experiments/2026-12-16/annotated.svg) | [两帧实拍与复核说明](experiments/2026-12-16/) · [原始候选](experiments/2026-12-16/raw/targets.json) |
| 导航与停车 | [任务点明细](experiments/2026-12-16/goals.csv) · [探索日志](experiments/2026-12-16/mission.json) | 任务点与罐体编号独立，坐标均使用本轮的地图坐标系 |

## 从检测框到地图

[YOLO11n 推理与 ROS 桥接](perception/)保留彩色帧的拍摄时间。车载 [RGB-D 配准](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/can_projection.py)将深度点投到彩色图，以内缩后的检测框、颜色和深度一致性筛选罐体表面点。[地图标注](robot/ros1/limo_maze_ros1/scripts/annotate_map.py)查询拍摄时刻的 TF，再由[多帧融合](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/annotations.py)关联同一个罐子。

[12 月 9 日实验报告](reports/2026-12-09/)记录了从相机接入到迷宫联调的过程。静止初测的 60 帧均检出可乐罐，另一次迷宫实测中有 122 次观测归入同一个目标。[融合过程图](reports/2026-12-09/data/fusion-map.png)和[分段均值](reports/2026-12-09/data/fusion-stages.csv)展示了估计值如何变化。两次实车建图使用不同的原点，不能把坐标直接叠加。

## 从前沿到停车点

[实车软件包与有效参数](robot/)保留考试采用的 ROS 1 Melodic 版本。[选点算法](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/frontier.py)综合路径长度和转向代价，允许通过窄通道，同时给停车与下一次转向预留更多空间。[导航参数](robot/ros1/limo_maze_ros1/config/melodic_diff.yaml)将位置容差从 10 cm 收紧至 4 cm。

[扩展实验](extensions/)用 12 月 9 日的八张实车地图比较两个版本。引入可见未知格奖励后，一张拐口快照改变了选点，其余七张结果不变。开发版与起步补扫的离线测试单独保存，考试最终轮沿用原版。

## 离线查看与复核

下载后，在浏览器打开 [dashboard/index.html](dashboard/index.html) 可拖动时间轴、定位观测点并查看检测图。打开 [reports/2026-12-09/index.html](reports/2026-12-09/index.html) 可阅读带视频和源码链接的实验报告，请保留目录结构。[汇报文件](presentations/)可分别下载。

在本目录使用 Python 3.11 和装有 Pillow、NumPy、OpenCV 的独立环境运行下列命令。检查仅访问本地文件，不连接车辆。第一项只需 Pillow。

```sh
python3 -B experiments/2026-12-16/check_results.py
python3 -B reports/2026-12-09/code/check_results.py
PYTHONPATH=robot/ros1/limo_maze_ros1/src python3 -B -m unittest discover -s robot/ros1/limo_maze_ros1/test -p 'test_*.py'
python3 -B extensions/replay_frontier.py
python3 -B -m unittest discover -s extensions/tests -p 'test_*.py'
```

重新运行推理需另备模型，文件名、SHA-256 与依赖见[识别部署说明](perception/)。车载驱动由车辆环境提供。公开版保留离线监控台和实测参数，未包含控制凭据、训练数据和固定场地的派点脚本。

项目基于[课程仓库](https://github.com/JunfengChen-robotics/hybrid_control_match/tree/405f0975149c6afe504299c1c6f1750575b59c5a)整理。实车包来自[小组项目的 a1cfb94 版本](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/tree/a1cfb94)，[改动记录](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/pull/4)保留了当时的代码讨论。
