# mission_five —— 关5 综合任务（视觉 + 避障 + 点云 进程级合并）

本文说明 `src/mission_five/` 里**每个文件**是干什么的、谁在用、改它会影响什么，并在开头给出最短运行步骤。

## 0. 一分钟看懂

这套代码把关5 拆成三层，进程之间只通过 ROS 话题见面：

| 层 | 进程 | 职责 |
|---|---|---|
| 仿真层 | Gazebo + PX4 SITL + MAVROS + `mission_spawner` | 出图（`/usb_cam`）、出雷达（`/laser/scan`）、出飞控状态、随机摆放柱子/门/环/板 |
| 决策层 | `mission_control.py`（内部 import `vision_mission.py`） | 状态机 + 视觉识别 + **唯一**发布 `/mavros/setpoint_raw/local` 的进程 |
| 感知层 | `avoidance_node`、`pillar_perception` | 前者算“怎么绕”（发速度建议），后者把人看成柱子（发位置） |

一条铁律：**避障永远不切模式、不解锁、不直接发 setpoint**，它只发“建议速度”，由主控决定用不用。

## 1. 怎么跑起来

```bash
# 每次新开终端先 source（顺序不能乱：catkin 的 setup 会重写 ROS_PACKAGE_PATH）
source /opt/ros/noetic/setup.bash
source ~/airhust_ws/devel/setup.bash
source ~/airhust_tutorial26_vision_lab/devel/setup.bash
source ~/airhust_tutorial26_complete_mission/devel/setup.bash
export ROS_PACKAGE_PATH=$HOME/airhust_ws/src:$HOME/airhust_tutorial26_vision_lab/src:$ROS_PACKAGE_PATH
source ~/PX4-Autopilot/Tools/simulation/gazebo/setup_gazebo.bash ~/PX4-Autopilot/ ~/PX4-Autopilot/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo
export DISPLAY=:0          # 没有它，Gazebo 相机不出图

# 编译
cd ~/airhust_tutorial26_complete_mission && catkin_make --pkg mission_five

# 一键跑（默认等 25 s 再起飞，可用 mission_delay 调）
roslaunch mission_five mission_five_full.launch gui:=true

# 或者分终端：先起仿真/感知/避障，再手动起主控
roslaunch mission_five mission_five_full.launch start_control:=false
rosrun mission_five mission_control.py
```

起来后先看这几条：

```bash
rosnode list                                  # /mission_control /avoidance_node /pillar_perception
rostopic hz /laser/scan                       # ≈10 Hz
rostopic hz /mavros/setpoint_raw/local        # ≈20 Hz
rostopic echo -n1 /mission/avoid_distance     # 100 = 前方 8 m 内无遮挡
rostopic echo -n1 /mission/qr_text            # 本次随机到的正确答案
```

## 2. 目录树

```
src/mission_five/
├── CMakeLists.txt                  # 编译规则
├── package.xml                     # 包声明与依赖
├── README.md                       # 本文件
├── config/
│   ├── avoidance.yaml              # 避障参数（14 个）
│   └── perception.yaml             # 柱子感知参数（6 个）
├── include/
│   └── avoidance_core.h            # 避障算法接口
├── launch/
│   ├── mission_five.launch         # 仿真 + 感知 + 避障
│   └── mission_five_full.launch    # 上面三个 + 主控（一键）
├── models/
│   ├── iris_mission/
│   │   ├── model.config            # Gazebo 模型描述
│   │   └── model.sdf               # iris + 下视相机 + 2D 雷达
│   └── logo_best.pt                # YOLO 三分类权重（6.5 MB）
├── scripts/
│   ├── vision_mission.py           # 视觉 + 飞控 + 任务流程（关4 版本衍生）
│   ├── mission_control.py          # 主控入口：给 Drone 打补丁接避障
│   ├── mission_demo.py             # 一键启动用：延时后拉起主控
│   └── avoid_bridge.py             # 避障话题的 Python 封装
└── src/
    ├── avoidance_core.cpp          # 避障算法实现
    ├── avoidance_node.cpp          # 避障 ROS 节点（壳）
    └── pillar_perception.cpp       # 雷达/点云 → 柱子位置
```

`scripts/__pycache__/` 是 Python 生成的缓存，可以删，不要提交。

---

## 3. 构建与包声明

### `CMakeLists.txt`（51 行）

定义 4 个构建产物：

| 产物 | 来源 | 说明 |
|---|---|---|
| `avoidance_core`（静态库） | `src/avoidance_core.cpp` | 纯算法，不依赖 ROS 节点生命周期，可以用 g++ 单独跑单测 |
| `avoidance_node`（可执行） | `src/avoidance_node.cpp` | 链接 `avoidance_core` |
| `pillar_perception`（可执行） | `src/pillar_perception.cpp` | 独立节点 |
| `mission_control.py` / `mission_demo.py` / `vision_mission.py` / `avoid_bridge.py` | `scripts/` | 由 `catkin_install_python` 安装到 `devel/lib/mission_five/` |

关键行：`include_directories(${catkin_INCLUDE_DIRS} include ${PCL_INCLUDE_DIRS})`——第一次编译报 `ros/ros.h: No such file` 就是漏了这一行。

### `package.xml`（60 行）

声明 `mission_five` 的依赖。实际用到的：`roscpp`（两个 C++ 节点）、`rospy`、`std_msgs`（Bool/Float32/String）、`geometry_msgs`（Point/Twist/PoseArray）、`sensor_msgs`（LaserScan/Image/PointCloud2）、`nav_msgs`（Odometry）、`mavros_msgs`（State/PositionTarget）、`cv_bridge`（图像转换）。`pcl_ros`/`pcl_conversions`/`tf2*` 是为“换点云输入”预留的。

### `README.md`

就是本文件。

---

## 4. 配置

两个 yaml 都通过 launch 里的 `<rosparam command="load">` 加载到**节点私有命名空间**（`/avoidance_node/`、`/pillar_perception/`），所以节点里用的是 `pnh.param`。

### `config/avoidance.yaml`（32 行）

| 参数 | 默认 | 作用 |
|---|---|---|
| `input_type` | `scan` | 障碍数据源：`scan`=LaserScan，`cloud`=PointCloud2 |
| `scan_topic` / `cloud_topic` | `/laser/scan` / `/cloud_registered` | 两个输入话题 |
| `rate` | 20.0 | 避障循环频率（Hz） |
| `enabled` | `false` | 上电初值；运行中由 `/mission/avoid_enable` 覆盖 |
| `wall_span_deg` | 45 | 连续多少度都有点就当作墙，整段不参与避障（0=关闭） |
| `target_x` / `target_y` | 0 / 0 | 目标初值，运行中由主控的 `/mission/avoid_target` 覆盖 |
| `R_outside` | 1.6 | 进入这个圈就切换成速度控制 |
| `R_inside` | 0.8 | 内层安全圈（旧方案里用于危险判定） |
| `p_xy` | 0.5 | 追踪速度与当前速度的融合权重（旧方案 `collision_avoidance` 用） |
| `p_R` / `p_r` | 0.6 / 1.2 | 引力/斥力权重（旧方案用，方案二不调用） |
| `vel_track_max` | 0.25 | 追踪速度上限（旧方案用） |
| `vel_collision_max` | 0.30 | 避障速度上限（旧方案用） |
| `vel_sp_max` | 0.30 | 最终速度限幅（防合成超限） |
| `range_min` / `range_max` | 0 / 359 | 参与计算的 bin 扇区（角度区间） |
| `z_band` | 0.30 | 只处理与当前高度差 ≤0.3 m 的点（2D 切片） |
| `min_obstacle_range` / `max_obstacle_range` | 0.15 / 8.0 | 雷达点的有效距离范围 |

### `config/perception.yaml`（15 行）

| 参数 | 默认 | 作用 |
|---|---|---|
| `input_type` | `scan` | `scan` 或 `cloud` |
| `scan_topic` / `cloud_topic` | `/laser/scan` / `/cloud_registered` | 输入话题 |
| `pub_topic` | `/obstacle_pillars` | 输出 `PoseArray` |
| `min_points` | 3 | 连续几个有效 bin 才算一根柱子 |
| `max_range` | 5.0 | 最远看多远（米） |
| `wall_span_deg` | 45 | 按角宽丢墙（0=不过滤） |
| `world_frame` | `true` | 输出世界系坐标（需要 `/mavros/local_position/odom`） |

---

## 5. 启动文件

### `launch/mission_five.launch`（24 行）

只起“仿真 + 感知 + 避障”，**不起主控**。适合分终端调试、看雷达数据。

```xml
<include file="$(find airhust_complete_mission)/launch/mission.launch">
  <arg name="gui" value="$(arg gui)"/>
  <arg name="sdf" value="$(find mission_five)/models/iris_mission/model.sdf"/>
</include>
<node pkg="mission_five" type="pillar_perception" name="pillar_perception">…</node>
<node pkg="mission_five" type="avoidance_node"   name="avoidance_node"   >…</node>
```

- `sdf` 参数是**换机体**的开关：默认 `iris_down_cam` 没有雷达，这里换成带雷达的 `iris_mission`。
- 两个节点各自把 `config/*.yaml` 加载进私有命名空间。

### `launch/mission_five_full.launch`（25 行）

在 `mission_five.launch` 外面再包一层，多起一个主控节点：

```xml
<node if="$(arg start_control)" pkg="mission_five" type="mission_demo.py"
      name="mission_control" output="screen">
  <env name="MISSION_DELAY" value="$(arg mission_delay)"/>
</node>
```

- `mission_delay`（默认 25 s）：等 PX4/MAVROS/Gazebo/场景生成就绪，避免主控抢跑。
- `start_control:=false` 时只起仿真和感知，主控自己 `rosrun`（方便断点调试）。

---

## 6. C++ 源码

### `include/avoidance_core.h`（78 行）——算法接口

对外暴露四类东西：

1. **雷达数据**：`bin_range[BIN_NUM]`（每个 1° bin 的最近障碍距离，`NO_OBSTACLE=100` 表示空）、`bin_valid`（有效 bin 数）、`distance_c` / `angle_c`（全局最近障碍）。
2. **参数**（`extern`，由 `avoidance_node` 用 `pnh.param` 灌入）：`R_outside`、`R_inside`、`z_band`、`vel_sp_max`、`wall_span_deg`、`range_min/max`、`min/max_obstacle_range` 等。
3. **位姿**：`struct Pose2D {x, y, z, yaw}` + `extern Pose2D g_pose`（替代原来 `template.h` 里的 `local_pos`）。
4. **函数**：

| 函数 | 职责 |
|---|---|
| `cal_min_distance()` | 遍历 bin，更新 `distance_c` / `angle_c` / `bin_valid` |
| `mask_wall_bins()` | 连续 ≥`wall_span_deg` 的扇区整段清空（墙过滤） |
| `direction_find(tx, ty, found=nullptr)` | 从目标方向起左右各 5° 试探，找到第一条“射线离障 ≥0.3 m”的方向；`found=false` 表示全挡 |
| `push()` | 障碍 <0.35 m 时反向推开，直接覆盖速度 |
| `speed_set(dir)` | 沿给定方向求 `d_front`，分段降速（0.30→0.08 m/s），转 ENU 写 `vel_sp_ENU` |
| `avoidance_step(tx, ty, vx, vy, active)` | 节拍入口：先判 `bin_valid`，再 `direction_find`，再 `speed_set` / `push`，最后置 `active` |
| `collision_avoidance(tx, ty)` | 旧方案（方案一），保留作对照，节点不调用 |

> `found` 这个输出参数是修 bug 加的：以前用 `dir < 0` 判全挡，会把合法的负角度（目标在左侧）误判成“全挡”而停车。

### `src/avoidance_core.cpp`（329 行）——算法实现

一次 `avoidance_step` 的顺序：

1. `bin_valid <= 0` → 不接管，`active=false`。
2. `direction_find(tx,ty,&found)`：`found=false`（全挡）→ 速度 0、`active=true`。
3. `speed_set(dir)`：沿绕行方向算走廊里最近的障碍距离，线性降速。
4. `distance_c < D_PUSH(0.35)` → `push()` 反向推开。
5. `active = (distance_c < R_outside)`，即 1.6 m 内有障碍就接管。

文件里留了 5 处 `TODO(优化插槽)`：`F_c` 小/大障碍、避障限幅、`rotation_yaw` 补偿、总速度限幅——组员想改算法就改这几处，节点不用动。

### `src/avoidance_node.cpp`（216 行）——ROS 壳

- 订阅：`/laser/scan`（或 `/cloud_registered`）、`/mavros/local_position/odom`、`/mission/avoid_target`、`/mission/avoid_enable`。
- 发布：`/mission/avoid_velocity`（Twist）、`/mission/avoid_active`（Bool，latched）、`/mission/avoid_distance`（Float32）。
- 主循环 20 Hz：`cal_min_distance()` → `mask_wall_bins()` → `avoidance_step()` → 发布。
- 开关逻辑：`g_enabled == false` 时只发 0 速度和 `active=false`，完全不接管。
- 不碰 `/mavros/setpoint_raw/local`，也不切模式——这是它能和主控共存的前提。

### `src/pillar_perception.cpp`（197 行）——柱子感知

- 输入 `/laser/scan` 或 `/cloud_registered`，把**连续有效**的 bin 归成一组（≥`min_points`），算均值坐标。
- 墙过滤：一组跨 ≥`wall_span_deg` 度就判为墙，直接丢弃（柱子 0.2 m 粗，1 m 外约 11°；墙是几十度）。
- `world_frame=true` 时用 `/mavros/local_position/odom` 把机体系坐标转世界系，发布 `PoseArray /obstacle_pillars`。

---

## 7. Python 脚本

### `scripts/vision_mission.py`（约 320 行）——视觉 + 飞控 + 任务流程

这是关4 的脚本改过来的，包含全部“飞”的逻辑。结构：

| 段 | 内容 |
|---|---|
| 常量 | `MASK_POSITION=3064`、`FLIGHT_HEIGHT=1.2`、`SCAN_HEIGHT=1.1`、`TOL=0.2`、`CONF=0.40`、`YAW_HOLD=0`、`V_CRUISE=2.0`、`V_NEAR=0.35`、`NEAR_DIST=2.0`、`MODEL_PATH`、`SPAWN_WORLD=(-9.5,-4)`、`local()`、`QR_XY`、`PADS`、`CORRIDOR_IN/OUT` |
| `set_avoid(on)` | 发布 `/mission/avoid_enable`（latched），是“代码里手动开避障”的开关 |
| `class Drone` | `/mavros/state` + `/mavros/local_position/odom` 回调；`publish_setpoint` / `stream` / `set_offboard` / `arm` / `fly_to` / `hover` / `land` |
| `class Camera` | 订阅 `/usb_cam/image_raw`，`wait_frame()` 取最新一帧 |
| `recognize_qrcode()` / `scan_qrcode()` | 二维码识别（多码优先，失败退回单码）；`scan_qrcode` 会降到 `SCAN_HEIGHT` 再取图 |
| `detect()` / `scan_image()` | YOLO 推理，返回 `(name, conf, cx, cy, w, h)` 列表；`scan_image` 降到扫描高度取图并打印 |
| `main()` | 起飞 → 走廊（开避障）→ 二维码 → 三块板依次识别 → 命中后回板正上方 → 0.45 m → `land()` |

`fly_to` 是限速追踪版：每 20 Hz 从实测位置朝目标前进 `v·dt`，不直接把终点丢给 PX4（否则会加速到 `MPC_XY_VEL_MAX`）。

### `scripts/mission_control.py`（119 行）——主控入口

不复制视觉代码，而是 `import vision_mission` 后给 `Drone` 打两个补丁：

1. `publish_velocity(vx, vy, z)`：`MASK_VELOCITY`（速度 xy + 高度 z + yaw）、`yaw=YAW_HOLD`。
2. `_fly_to(...)`：如果避障被打开（`avoid.enabled`）→ 限速追踪 + `active` 时改发速度；没打开 → 直发终点、不限速。

最后 `vm.main()`，所以**任务流程仍然只有一份**（在 `vision_mission.py` 里）。

### `scripts/mission_demo.py`（30 行）——一键启动的“点火器”

`sleep(MISSION_DELAY)` 之后用 `runpy.run_path` 以 `__main__` 身份运行 `mission_control.py`。

为什么不用 `import`：`catkin_install_python` 在 `devel/lib/mission_five/` 生成的是 **relay 脚本**（590 B，把源码 `exec` 进临时字典），import 它得到的是空模块，会报 `module 'mission_control' has no attribute 'main'`。

### `scripts/avoid_bridge.py`（46 行）——避障话题封装

`AvoidBridge` 把五个话题包成一个对象：

- 订阅：`avoid_velocity`（Twist）、`avoid_active`（Bool）、`avoid_distance`（Float32）、`avoid_enable`（Bool）
- 发布：`avoid_target`（Point）
- 属性：`active`、`enabled`、`vx`、`vy`、`distance`

主控里只用三句：`AvoidBridge()`、`set_target(x,y)`、`if active: 用 vx/vy`。

---

## 8. 模型

### `models/iris_mission/model.config`（11 行）

Gazebo 模型清单：模型名 `iris_mission`、SDF 版本、作者、一句话描述。Gazebo 通过它找到 `model.sdf`。

### `models/iris_mission/model.sdf`（62 行）

在 `model://iris` 基础上加两个传感器：

| 传感器 | 参数 | 话题 |
|---|---|---|
| 下视相机 `usb_cam` | pose `0 0 -0.1 0 1.5708 0`（朝下） | `/usb_cam/image_raw`（相机模型内部定义） |
| 2D 激光 `lidar_link` | 360 线、10 Hz、0.12~8 m、装在 `base_link` 上方 5 cm、0° 朝机头、`libgazebo_ros_laser.so` | `/laser/scan`（`frame_id=lidar_link`） |

要点：`lidar_link` 是 fixed joint、无安装偏航，所以 `direction_find` 里 yaw=0 时“机体系=世界系”。

### `models/logo_best.pt`（6.5 MB）

YOLO 三分类权重：`0: doubao`、`1: pangu`、`2: qianwen`，`imgsz=640`，训练集是合成图（程序背景 + 随机旋转/透视/光照）。由 `vision_mission.MODEL_PATH` 加载。

---

## 9. 一次运行的调用链

```
roslaunch mission_five mission_five_full.launch
  ├─ mission_five.launch
  │   ├─ airhust_complete_mission/mission.launch   # Gazebo + PX4 + MAVROS + mission_spawner
  │   ├─ pillar_perception   ← /laser/scan         → /obstacle_pillars
  │   └─ avoidance_node      ← /laser/scan, /odom, /mission/avoid_target, /mission/avoid_enable
  │                                                   → /mission/avoid_velocity|active|distance
  └─ mission_demo.py（等 25 s）
      └─ mission_control.py → vision_mission.main()
          ├─ Drone: /mavros/state, /mavros/local_position/odom → /mavros/setpoint_raw/local
          ├─ Camera: /usb_cam/image_raw
          └─ 每 50 ms: AvoidBridge.set_target()，active 时改发速度
```

## 10. 话题总表

| 话题 | 类型 | 发布者 | 订阅者 |
|---|---|---|---|
| `/laser/scan` | LaserScan | Gazebo 雷达 | `avoidance_node`、`pillar_perception` |
| `/usb_cam/image_raw` | Image | Gazebo 相机 | `vision_mission`（Camera） |
| `/mavros/state` | mavros_msgs/State | MAVROS | `vision_mission`（Drone） |
| `/mavros/local_position/odom` | Odometry | MAVROS | `vision_mission`、`avoidance_node`、`pillar_perception` |
| `/mavros/setpoint_raw/local` | PositionTarget | `vision_mission` | PX4 |
| `/mission/avoid_target` | Point | `avoid_bridge` | `avoidance_node` |
| `/mission/avoid_enable` | Bool | `vision_mission.set_avoid()` | `avoidance_node`、`avoid_bridge` |
| `/mission/avoid_velocity` | Twist | `avoidance_node` | `avoid_bridge` |
| `/mission/avoid_active` | Bool | `avoidance_node` | `avoid_bridge` |
| `/mission/avoid_distance` | Float32 | `avoidance_node` | 调试 |
| `/obstacle_pillars` | PoseArray | `pillar_perception` | 调试 / 点云组 |
| `/mission/qr_text` | String | `mission_spawner`（原包） | 调试 |

## 11. 常见改动 → 改哪个文件

| 想改什么 | 改哪里 |
|---|---|
| 巡航高度 / 扫描高度 / 到点容差 | `scripts/vision_mission.py` 顶部常量 |
| 飞行限速 | 同上 `V_CRUISE` / `V_NEAR` / `NEAR_DIST`；或 `mission_control.py` 的 `_fly_to` |
| 机头是否固定 | 同上 `YAW_HOLD` |
| 识别置信度 | 同上 `CONF` |
| 哪一段开避障 | 同上 `main()` 里的 `set_avoid(True/False)` |
| 避障灵敏度 / 速度上限 | `config/avoidance.yaml`（`R_outside`、`vel_sp_max`、`wall_span_deg`…） |
| 柱子分组、墙过滤 | `config/perception.yaml` |
| 换模型 | 替换 `models/logo_best.pt`，形状不用改（`MODEL_PATH` 已指向它） |
| 换机体/加传感器 | `models/iris_mission/model.sdf` + launch 的 `sdf` 参数 |
| 换起降点 | `vision_mission.py` 的 `SPAWN_WORLD`（局部坐标原点=起飞点） |

## 12. 已知问题与注意

1. **走廊段实际走 y=2.5**：现在的航序是 `fly_to(0,2.5)` → `fly_to(7,2.5)` → `fly_to(7,-3)` → `fly_to(13,-3)`，等于从柱阵北侧绕过去，不在柱阵里穿；柱子区在 y=0~-6。
2. **`V_CRUISE = 2.0`**：如果想让避障接管更从容，可以调回 0.8~1.0；值为 2.0 时 1.6 m 的接管窗口只有约 0.8 s。
3. `SCAN_HEIGHT=1.1`、`FLIGHT_HEIGHT=1.2`：识别时会从 1.2 降到 1.1，雷达平面 1.15 m，仍在柱高 1.5 m 以下，柱子可见。
4. 启动前务必确认 `DISPLAY=:0` 和 PX4 的两条 `ROS_PACKAGE_PATH`，否则分别会“相机不出图”和 `Resource not found: px4`。
