# LIMO 实车探索与可乐罐定位

**[赛场回放 · 28 秒](experiments/2026-12-16/replay.mp4)　[离线交互回放](dashboard/)　[实验报告 · PDF](reports/2026-12-09/docs/LIMO-report.pdf)　[四份期末汇报](presentations/)　[YOLO11n 权重与示例](perception/)**

2026 年混杂控制系统课程项目。我们用四轮差速 LIMO 在未知迷宫中探索、建图并定位红色可乐罐。一次识别只提供一帧观测，小车会继续选择观测点，同一罐体的后续观测则用于更新它在地图上的位置。

![12 月 16 日赛场轨迹与两处经复核的罐体标注](experiments/2026-12-16/trajectory.png)

## 如何阅读赛场记录

12 月 16 日，小车起步时位于未观测栅格，我们补发了一个起步点。探索器随后自动选出 16 个观测点，全部 17 个点均由 `move_base` 规划并到达。停车时还有 41 个前沿格，没有新的观测点满足通行和停车条件。确认停车后，我们另行保存了地图。

| 要核对的问题 | 对应文件 | 读图提示 |
| --- | --- | --- |
| 小车走到了哪里？ | [轨迹](experiments/2026-12-16/trajectory.jsonl) · [任务点明细](experiments/2026-12-16/goals.csv) · [探索日志](experiments/2026-12-16/mission.json) | 轨迹包含 1,332 条位姿记录。探索日志只统计自动选出的 16 个点 |
| 地图如何加载？ | [map.png](experiments/2026-12-16/map.png) · [map.yaml](experiments/2026-12-16/map.yaml) · [原始 PGM](experiments/2026-12-16/raw/map.pgm) | 将 PNG 与 YAML 放在同一目录，每格 5 cm。黑色为障碍，白色为空地，灰色为未知区域 |
| 为什么地图上只标了 02 和 03？ | [原始候选](experiments/2026-12-16/raw/targets.json) · [图像与复核说明](experiments/2026-12-16/) · [标注地图](experiments/2026-12-16/annotated.svg) | 01 对应围挡外的门板误报，复核保留 02 和 03，沿用原编号 |
| 最终提交的数量和位置是什么？ | [targets.txt](experiments/2026-12-16/targets.txt) · [coordinates.csv](experiments/2026-12-16/coordinates.csv) | 2 个场内可乐罐，坐标单位为米。罐体位置与导航停车点分别记录 |

## 实车系统如何协同

车载 Ubuntu 18.04 与 ROS 1 Melodic 负责传感器、建图、坐标变换、导航和标注。电脑通过 ONNX Runtime 运行 YOLO11n，把带原始拍摄时间的检测框返回给小车。两端的接口与参数分别见[识别部署](perception/)和[实车配置](robot/)。

```mermaid
flowchart TD
    A["激光雷达与里程计"] --> B["GMapping 建图与定位"]
    B --> C["Frontier 选择观测点"]
    C --> D["move_base 规划与行驶"]
    D --> A
    E["彩色图"] --> F["电脑端 YOLO11n 检测"]
    F --> G["匹配拍摄时刻的彩色图与深度图"]
    H["原生深度图与相机标定"] --> G
    G --> I["深度配准与罐体表面取点"]
    I --> J["按拍摄时刻查询 TF"]
    B --> J
    J --> K["多帧关联与位置更新"]
    K --> L["带可乐罐标注的地图"]
    B --> L
```

### 从一帧检测到一个地图标记

**对齐两路图像。** 实测彩色图为 640 × 480，原生深度图为 640 × 400。两路相机的光心和视角也不同，仅缩放图片无法让相同像素对应同一物体。[帧匹配](robot/ros1/limo_maze_ros1/scripts/can_mapper.py)根据检测结果找回原始彩色帧，选取时间差不超过 35 ms 的深度帧。[配准算法](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/can_projection.py)先由深度相机内参反投影，再通过两相机的外参变换到彩色相机坐标系，最后投到彩色图。多个点落到同一像素时取最近的可见表面。

**从框内取点。** 检测框的角落可能包含墙面或地面。每边向内收缩对应宽或高的 15%，保留中心约 49% 的面积。程序先用 HSV 筛出红色，再检查深度分布是否集中。保留至少 12 个核心点时，分别取 x、y、z 的中位数，得到罐体表面代表点。

**把多次观测合为一个标记。** [地图标注节点](robot/ros1/limo_maze_ros1/scripts/annotate_map.py)使用拍摄时刻的 TF 完成坐标变换。[融合器](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/annotations.py)在地图平面上找 25 cm 内最近的同类目标，默认在 3 秒内获得 3 个不同时间戳的观测后确认，再按累计命中次数更新均值。

以 [12 月 9 日的迷宫实测](reports/2026-12-09/)为例，累计 6、24、65 次观测时，位置均值与第 122 次的最终均值分别相距 17.94、7.39、1.67 cm。[融合过程图](reports/2026-12-09/data/fusion-map.png)和[分段数据](reports/2026-12-09/data/fusion-stages.csv)展示了估计值的变化，绝对定位误差还需要独立测量的真值。两轮实测分别建图，坐标不能直接叠加。

### 从一个前沿格到一个停车点

地图上与未知区域相邻的空地是探索前沿。小车需要在已知空地上找到能看见前沿的位置。[选点算法](robot/ros1/limo_maze_ros1/src/limo_maze_ros1/frontier.py)沿可通行路径的首尾各取约 15 cm 估算方向，将起步转角和抵达后朝向观测区域所需的转角折算为弧长，与路径、观测距离一起评分。这样，直线距离较近却需要绕过墙角的点，也会计入转向开销。

| 实车问题 | 调整方法 | 规划中的作用 |
| --- | --- | --- |
| 窄道被判为不可通行 | 规划净空半径由 25 cm 调为 21 cm | 在 5 cm 栅格上，通行时从边界向内排除的范围由 5 圈减为 4 圈 |
| 到点后车身贴墙 | [位置容差](robot/ros1/limo_maze_ros1/config/melodic_diff.yaml)由 10 cm 收紧至 4 cm | 停车点从排除 5 圈后的区域中选取，为停车偏差留出额外一圈 |
| 下一次转身空间不足 | 优先选择排除 6 圈后仍可用的停车点 | 仅满足 5 圈条件的停车点增加 4 分代价，有宽敞位置时优先选用 |

考试最终轮使用 12 月 9 日的实测版。[扩展实验](extensions/)另外用八张历史实车地图比较了加入可见未知格奖励前后的选点，其中一张拐口快照改变了选择。[逐帧对照](extensions/results/comparison.csv)保存两版决策，开发版和起步补扫均未用于考试最终轮。

## 在电脑上复核

**只看回放**可以下载 [dashboard/index.html](dashboard/index.html) 后用浏览器离线打开，拖动时间轴或点击任务点查看定位和抓拍。查看[带视频的实验报告](reports/2026-12-09/index.html)时，请下载整个目录并保持附件的相对路径。

**重新运行模型**时，从本目录进入 Python 3.11 虚拟环境。下面的命令使用随附的 [ONNX](perception/models/coke_yolo11n.onnx)，不需要 GPU、ROS 或小车。[PT 原始权重](perception/models/coke_yolo11n.pt)用于对照与重新导出，文件校验和模型许可见[识别说明](perception/)。

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r perception/requirements.txt Pillow
python -B perception/check_bench.py
```

**核对保存结果与算法**时，在同一环境执行下列命令。第一项核对赛场文件摘要、地图像素、任务回执及两帧图像的重投影。第二项读取已保存的 12 月 9 日数据。后面三项分别运行车载包测试、八张地图对照和扩展算法测试。

```sh
python -B experiments/2026-12-16/check_results.py
python -B reports/2026-12-09/code/check_results.py
PYTHONPATH=robot/ros1/limo_maze_ros1/src python -B -m unittest discover -s robot/ros1/limo_maze_ros1/test -p 'test_*.py'
python -B extensions/replay_frontier.py
python -B -m unittest discover -s extensions/tests -p 'test_*.py'
```

项目基于[课程仓库](https://github.com/JunfengChen-robotics/hybrid_control_match/tree/405f0975149c6afe504299c1c6f1750575b59c5a)整理。实车包来自[小组项目的 a1cfb94 版本](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/tree/a1cfb94)，[改动记录](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/pull/4)保留当时的代码讨论。厂商驱动由车辆环境提供。公开资料不含控制凭据、训练数据和固定场地的派点脚本。
