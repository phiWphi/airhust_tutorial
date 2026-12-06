# mission_five —— 关5 综合任务（视觉 + 避障 + 点云 进程级合并）

## 文件

| 文件 | 作用 |
|---|---|
| `scripts/mission_control.py` | 主控（唯一发布 `/mavros/setpoint_raw/local` 的节点） |
| `scripts/mission_demo.py` | 一键启动用：等 25 s 再调 `mission_control.main()` |
| `scripts/vision_mission.py` | 视觉识别（二维码 + 三块 logo 板，模型用包内 `logo_best.pt`） |
| `scripts/avoid_bridge.py` | 避障桥：转发目标点、接收速度/接管状态 |
| `src/avoidance_node.cpp` + `src/avoidance_core.cpp` | 避障节点与算法核心（5 处 `TODO(优化插槽)`） |
| `src/pillar_perception.cpp` | 点云/雷达 → 柱子位置 |
| `config/*.yaml` | 全部可调参数 |
| `launch/mission_five.launch` | 仿真 + 感知 + 避障 |
| `launch/mission_five_full.launch` | 一键：仿真 + 感知 + 避障 + 主控 |
| `models/iris_mission/model.sdf` | iris + 下视相机 + 360° 2D 雷达 |
| `models/logo_best.pt` | 三分类 YOLO 权重（doubao / pangu / qianwen） |

## 运行

```bash
# 0) 每次新开终端先 source（顺序不能乱：catkin 的 setup 会重写 ROS_PACKAGE_PATH）
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
source ~/airhust_tutorial26_vision_lab/devel/setup.bash
source ~/airhust_tutorial26_complete_mission/devel/setup.bash
export ROS_PACKAGE_PATH=$HOME/airhust_ws/src:$HOME/airhust_tutorial26_vision_lab/src:$ROS_PACKAGE_PATH
source ~/PX4-Autopilot/Tools/simulation/gazebo/setup_gazebo.bash ~/PX4-Autopilot/ ~/PX4-Autopilot/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo
export DISPLAY=:0          # 没有它，Gazebo 相机不出图

# 1) 编译
cd ~/airhust_tutorial26_complete_mission && catkin_make --pkg mission_five

# 2) 一键跑（默认等 25 s 再起飞；mission_delay:=30 可调）
roslaunch mission_five mission_five_full.launch gui:=true

# 3) 或者分终端：先只起仿真/感知/避障，再手动起主控
roslaunch mission_five mission_five_full.launch start_control:=false
rosrun mission_five mission_control.py
```

## 起来后先看这几条

```bash
rosnode list                                  # /mission_control /avoidance_node /pillar_perception
rostopic hz /laser/scan                       # ≈10 Hz
rostopic hz /mavros/setpoint_raw/local        # ≈20 Hz
rostopic echo -n1 /mission/avoid_distance     # 100 = 前方 8 m 内无遮挡
rostopic echo -n1 /mission/qr_text            # 本次随机到的正确答案
```

## 相对路径约定

- Python 一律基于 `os.path.dirname(os.path.abspath(__file__))` 或 `rospkg.RosPack().get_path("mission_five")`
- launch 一律 `$(find mission_five)`
- 仓库内不出现 `/home/...` 绝对路径

## 接口速查

| 话题 | 类型 | 方向 |
|---|---|---|
| `/laser/scan` | sensor_msgs/LaserScan | 仿真 → 感知/避障 |
| `/obstacle_pillars` | geometry_msgs/PoseArray | 感知 → 调试 |
| `/mission/avoid_target` | geometry_msgs/Point | 主控 → 避障 |
| `/mission/avoid_velocity` | geometry_msgs/Twist | 避障 → 主控 |
| `/mission/avoid_active` | std_msgs/Bool | 避障 → 主控（latched） |
| `/mission/avoid_distance` | std_msgs/Float32 | 避障 → 调试 |
| `/vision/logo` | std_msgs/String | 视觉 → 主控（latched） |
| `/vision/target_point` | geometry_msgs/Point | 视觉 → 主控 |
| `/mission/qr_text` | std_msgs/String | 场景生成器 → 调试（本次答案） |

## 参数

- 避障：`config/avoidance.yaml`（`R_outside` 1.6、`vel_sp_max` 0.30、`z_band` 0.30…）
- 感知：`config/perception.yaml`（`min_points` 3、`max_range` 5.0、`world_frame` true）
- 视觉/主控常量：`scripts/vision_mission.py` 顶部（`CONF`、`FLIGHT_HEIGHT`、`SCAN_HEIGHT`、`TOL`、`SPAWN_WORLD`）

## 限速与固定视角

`fly_to` 分两种模式：**避障关闭**时直发终点、不限速（飞得快）；**避障打开**（`/mission/avoid_enable=true`）时每 20 Hz 从实测位置朝目标前进 `v·dt`，用中间点做位置设定点，给避障留反应时间：

| 常量 | 值 | 作用 |
|---|---|---|
| `V_CRUISE` | 0.8 m/s | 巡航限速；**只在避障开启（`/mission/avoid_enable=true`）时生效**，关闭时直发终点不限速 |
| `V_NEAR` | 0.35 m/s | 距目标 2 m 内自动减速，末段更稳 |
| `NEAR_DIST` | 2.0 m | 减速触发距离 |
| `YAW_HOLD` | 0.0 rad | 全程机头朝 +x；`publish_setpoint` / `publish_velocity` 都用它，避免 yaw 自反馈导致视角自转 |
| `fly_to(timeout=)` | 120 s | 限速后长航段变慢，超时要放宽 |
| `FLIGHT_HEIGHT` | 1.2 m | 巡航/悬停高度；起飞后悬停 3 s（任务书得分项） |

两条注意：

1. 不要用 `IGNORE_YAW`（1024）来“忽略 yaw”——速度模式下 PX4 会让机头自由漂；要“不转”必须显式命令 `yaw = 0`。
2. 雷达/相机都是固定安装（`lidar_link` 无偏航），所以朝向固定不影响感知；若以后给雷达加安装偏角，要在 `direction_find` 里补 `LIDAR_YAW_OFFSET`。

## 避障的开关（代码里手动开）

避障默认**不接管**，由主控代码在需要的那一段前后各调一次：

```python
from vision_mission import set_avoid

set_avoid(True)                       # 进走廊前：发布 /mission/avoid_enable = true
drone.fly_to(*CORRIDOR_IN, FLIGHT_HEIGHT)
drone.fly_to(*CORRIDOR_OUT, FLIGHT_HEIGHT)
set_avoid(False)                      # 出走廊立刻关
```

- `vision_mission.py` 里的 `set_avoid(on)` 发布 `/mission/avoid_enable`（`std_msgs/Bool`，latched）。
- `avoidance_node` 收到 `false` 时只发 0 速度 + `active=false`，飞机完全回到位置控制；`enabled` 参数（`config/avoidance.yaml`，默认 `false`）是它的上电初值。
- 也可以在命令行临时干预：`rostopic pub -1 /mission/avoid_enable std_msgs/Bool "data: true"`。

## 只躲柱子，不躲墙

雷达贴地 1.25 m 扫一圈，场地四周的墙和门的侧墙都会回波。区分办法是**角宽**：

| 目标 | 1 m 处角宽 | 0.5 m 处角宽 |
|---|---|---|
| 柱子（直径 0.2 m） | ≈11° | ≈23° |
| 墙（几米长的平面） | 几十度~上百° | 几十度~上百° |

- `avoidance_core.cpp` 的 `mask_wall_bins()`：`bin_range` 里连续 ≥ `wall_span_deg`（默认 45°）个 bin 都有点，就把整段清成 `NO_OBSTACLE`，再进 `cal_min_distance()`。
- `pillar_perception.cpp` 的 `flush()` 里同样按角宽丢弃，`/obstacle_pillars` 只输出柱子。
- 参数在 `config/avoidance.yaml` 与 `config/perception.yaml` 的 `wall_span_deg`；设为 0 关闭过滤（退化为“墙也躲”）。

## 详细文档

- `关5_系统架构与源码合并说明.docx`（架构、合并六步、运行、调参、常见问题）
- `关5_架构与运行说明.pptx`（答辩用 12 页）



