// 避障算法核心（来自"避障方案二"的 avoidance.h，去掉对 template.h 的依赖）
//
// 与原文件的区别只有一处：原来算法直接读 template.h 里的 local_pos / yaw，
// 这里改成读本文件声明的 g_pose（节点在 /mavros/local_position/odom 回调里写）。
// 算法本身（direction_find / speed_set / push / cal_min_distance / collision_avoidance）
// 一行逻辑都没有改。
#pragma once

#include <cmath>
#include <std_msgs/Bool.h>

#define BIN_NUM      360          // 水平方向 1 度一个 bin
#define NO_OBSTACLE  100.0f       // 该方向无有效点时的哨兵距离 [m]

// 机体位姿（由节点每帧写入，算法只读；局部系，与 /mavros/local_position 一致）
struct Pose2D
{
    double x, y, z, yaw;
};
extern Pose2D g_pose;

//----------------------------------- 雷达 / 切片参数 -----------------------------------
extern float bin_range[BIN_NUM];      // 每个 bin 内最近障碍物的水平距离 [m]
extern int   bin_valid;               // 本帧有数据的 bin 个数（调试用）
extern int   range_min;               // 参与搜索的最小 bin [度]
extern int   range_max;               // 参与搜索的最大 bin [度]
extern float z_band;                  // "0 度平面"上下取点的高度带 [m]
extern float min_obstacle_range;      // 小于该距离的点丢弃（自车/地面噪点） [m]
extern float max_obstacle_range;      // 大于该距离的点丢弃 [m]
extern float wall_span_deg;           // 连续这么多度都有点 => 当成墙，不参与避障 [度]（0 = 关闭过滤）

//----------------------------------- 算法参数 ------------------------------------------
extern float R_outside, R_inside;     // 安全半径
extern float p_R;                     // 大圈比例参数
extern float p_r;                     // 小圈比例参数
extern float p_xy;                    // 追踪部分位置环 P
extern float vel_track_max;           // 追踪部分速度限幅
extern float vel_collision_max;       // 躲避障碍部分速度限幅
extern float vel_sp_max;              // 总速度限幅

//----------------------------------- 中间量 / 输出 -------------------------------------
extern float distance_c, angle_c;     // 最近障碍物距离[m] / 机体系角度[度]
extern float distance_cx, distance_cy;
extern float vel_track[2];
extern float vel_collision[2];
extern float vel_collision_ENU[2];
extern std_msgs::Bool flag_collision_avoidance;
extern float vel_sp_ENU[2];           // ENU 下总速度（节点发出去的就是它）
extern float chosen_dir;              // 本拍选中的机体系方向[度]（调试用）

//----------------------------------- 算法接口 ------------------------------------------
void rotation_yaw(float yaw_angle, float input[2], float output[2]);

// 在 360 个 bin 里找一条可走的射线：离所有点的垂距都 >= R_SAFE，且尽量靠近目标方向
// 返回：机体系方向[度]（0 度 = 机头，逆时针为正）；全挡或这一帧没数据返回 -1
// found：可选输出。true = 找到了可走方向（此时返回值可能是任意角度，包括负角度）；
//        false = 真的全挡 / 没数据。调用方必须用它判断，不能用 dir < 0。
float direction_find(float target_x, float target_y, bool* found = nullptr);

// 墙体过滤：把"连续 wall_span_deg 个 bin 都有点"的扇区整段清空。
// 柱子只有 0.2 m 粗（1 m 外约 11°、0.35 m 外约 32°），墙是几米长的平面，
// 近处一扫就是几十度，用角宽就能把墙和柱子分开。必须在 cal_min_distance() 之前调用。
void mask_wall_bins();

// 统计 range_min..range_max 内最近的障碍物（写 distance_c / angle_c / bin_valid）
void cal_min_distance();

// 距离过近时的"推开"速度，直接覆盖 vel_sp_ENU（由 avoidance_step 调用）
void push();

// 给一个选中的方向 dir（机体系，度），算速度并写 vel_sp_ENU（世界系）
void speed_set(float dir);

// 方案二已不调用，保留作对照（原 template 的"追踪 + 抑制"版本）
void collision_avoidance(float target_x, float target_y);

// 节点每拍调用：算速度 + 是否该由避障接管（active）
void avoidance_step(float target_x, float target_y, float& vx, float& vy, bool& active);
