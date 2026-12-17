# LIMO 四轮差速实车 · ROS 1 Melodic

[`ros1/limo_maze_ros1`](ros1/limo_maze_ros1/) 保留 2026 年 12 月 9 日实测归档中的完整 catkin 包与测试，对应[上游 PR #4](https://github.com/optpessmistic/LIMO_Map_Nav_FromSimToRel/pull/4)。12 月 16 日考试最终轮也使用了这版探索器。后续的选点评估代码单独放在 [extensions](../extensions/)，没有并入本包。

## 从传感器到地图

我们沿用原项目的 GMapping 建图、Frontier 探索框架、`move_base` 导航和地图标注。实车适配主要集中在三处。

| 入口 | 实车处理 |
| --- | --- |
| [can_mapper.py](ros1/limo_maze_ros1/scripts/can_mapper.py) 和 [can_projection.py](ros1/limo_maze_ros1/src/limo_maze_ros1/can_projection.py) | 用检测框的采集时间戳找回原彩色帧，匹配相差不超过 35 ms 的原生深度帧。按两路相机内参和 TF 外参重投影，检测框四边各内缩 15%，再筛选红色、深度一致的表面点。 |
| [annotate_map.py](ros1/limo_maze_ros1/scripts/annotate_map.py) 和 [annotations.py](ros1/limo_maze_ros1/src/limo_maze_ros1/annotations.py) | 复用采集时刻的 TF 将三维点变换到 `map`。按平面距离 0.25 m 关联同类观测，默认 3 s 内至少 3 个不同时间戳确认，随后更新均值。 |
| [frontier.py](ros1/limo_maze_ros1/src/limo_maze_ros1/frontier.py) 和 [explore_maze.py](ros1/limo_maze_ros1/scripts/explore_maze.py) | 在已知空地上选观测点，综合路径长度、起步转角、抵达方向与观测方向之差。5 cm 栅格下，通行、可停车和优先停车分别按 4、5、6 圈筛选，转向余量不足的可停点增加 4 分代价。实际路径和速度由 `move_base` 规划。 |

## 两次实测的设置

车载环境为 Ubuntu 18.04.6、aarch64、ROS 1 Melodic、Python 2.7。底盘、YDLIDAR X2L 和 Orbbec DaBai 驱动由车辆环境提供。电脑端运行 [YOLO 推理服务](../perception/)，车载 ROS 负责相机桥接、深度配准、建图、规划和保存。

12 月 9 日最终轮与 12 月 16 日考试最终轮都先启动建图、导航和标注，临时启动配置移出了自动派点节点，待状态检查通过后才单独开启探索。下表记录当时的有效设置。归档包 [melodic_maze.launch](ros1/limo_maze_ros1/launch/melodic_maze.launch) 的 `small_maze` 预设收录了相应调参，默认关闭自主探索。只读取 YAML 会漏掉 [online_mapping.launch](ros1/limo_maze_ros1/launch/online_mapping.launch) 的覆盖值。

| 环节 | 两轮实测配置 |
| --- | --- |
| 建图 | 雷达配置角域 −180° 至 180°，GMapping 分辨率 0.05 m，地图发布间隔 5 s，规划读取原始 `/map`。角域不保证每个方向有回波。 |
| 导航 | `use_vendor_navigation=false`，NavfnROS 禁止穿越未知区，局部使用 TrajectoryPlannerROS。前进速度参数下限 0.055、上限 0.12 m/s，全局和局部车身轮廓各外扩 0.01 m。 |
| 到点 | `xy_goal_tolerance=0.04` m，`yaw_goal_tolerance=0.60` rad。车身轮廓为 0.322 × 0.220 m，见 [costmap.yaml](ros1/limo_maze_ros1/config/costmap.yaml)。 |
| 探索 | 规划净空半径 `robot_radius_m=0.21` m，单目标限时 150 s，单次任务限时 1500 s。启用 `can_detector` 和 `require_perception`，要求识别持续处理图像。 |

**[12 月 9 日实验](../reports/2026-12-09/)** 中，探索器在起点附近重复选择相邻观测点。我们为通道和末端各补设一个观测点，由 `move_base` 规划并行驶，最终地图中一个目标融合了 122 次观测。

**[12 月 16 日考试](../experiments/2026-12-16/)** 从零建图，最终轮没有运行起步补扫。首次车体中心落在未知格，探索器以 `base_not_in_free_space` 结束，未发出目标。我们沿用该轮地图，单独下发一个起步观测点，随后由原版探索器选择 16 个点。17 个目标均收到成功回执。此时连通区域仍有 41 个前沿格，探索器以 `frontiers_without_new_safe_goal` 结束。确认停车后另行保存快照，三个候选经人工复核保留两个。这个结果无法证明全场覆盖或所有目标均已找到。目标坐标是罐体表面估计值，不能当作停车点。

## 构建、静态检查与测试

将 `ros1/limo_maze_ros1` 放入已有 catkin 工作空间的 `src/`，按 [package.xml](ros1/limo_maze_ros1/package.xml) 安装依赖，在工作空间根目录执行 `catkin_make` 并加载 `devel/setup.bash`。驱动需发布 `/scan`、`/odom`、两路相机图像及内参，并提供 `odom → base_link` 与各传感器 TF。GMapping 提供 `map → odom`。静止联调时使用 `roslaunch limo_maze_ros1 melodic_maze.launch autonomous:=false can_detector:=true`，该配置不启动导航和探索节点。桥接需另行配置。

在本目录可运行以下离线命令。纯 Python 测试依赖 NumPy、OpenCV，`ros_*.py` 是另需隔离 ROS 环境的集成测试，不在此命令范围内。

```sh
PYTHONPATH=ros1/limo_maze_ros1/src python3 -B -m unittest discover -s ros1/limo_maze_ros1/test -p 'test_*.py'
python3 tools/field_profile.py
```

[field_profile.py](tools/field_profile.py) 输出整理后的 16 项参考值，附加 `--check params.yaml` 可用 PyYAML 离线比对已保存的根命名空间参数，不连接 ROS。[collect_limo_ros1_inventory.sh](tools/collect_limo_ros1_inventory.sh) 保留原项目的只读环境检查，`--topic-samples` 会查询已有 ROS master 并抽查 `/scan`、`/odom` 和 `/tf`。参数匹配不能替代现场对车身、制动、回波、定位和控制模式的检查。本目录未提供旧场地派点脚本。
