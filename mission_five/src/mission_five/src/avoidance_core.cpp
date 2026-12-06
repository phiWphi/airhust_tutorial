// 避障算法核心 —— 原样移植"避障方案二"的 avoidance.h
//
// 只把 template.h 的依赖换成 g_pose（其余逻辑、注释、参数、变量名保持一致）。
// 节点负责：把 /laser/scan 或 /cloud_registered 填进 bin_range[]，然后每拍调用
// avoidance_step()，把 (vx, vy, active) 发到 /mission/avoid_*。
#include "avoidance_core.h"

//全局变量
//--------------------------------------------雷达（三维点云）--------------------------------------------------
float bin_range[BIN_NUM];                                       //每个 bin 内最近障碍物的水平距离 [m]
int   bin_valid = 0;                                            //本帧有数据的 bin 个数（调试用）

int range_min = 0;                                              //参与搜索的最小 bin [度]
int range_max = 359;                                            //参与搜索的最大 bin [度]

float z_band             = 0.30f;                               //"0 度平面"上下取点的高度带 [m]
float min_obstacle_range = 0.15f;                               //小于该距离的点丢弃（自车/地面噪点） [m]
float max_obstacle_range = 8.00f;                               //大于该距离的点丢弃 [m]
float wall_span_deg      = 45.0f;                               //连续这么多度都有点 => 当成墙 [度]（0 = 关闭）

//--------------------------------------------算法相关--------------------------------------------------
float R_outside = 1.6f, R_inside = 0.8f;                        //安全半径 [避障算法相关参数]
float p_R = 0.6f;                                               //大圈比例参数
float p_r = 1.2f;                                               //小圈比例参数
float distance_c = NO_OBSTACLE, angle_c = 0;                    //最近障碍物距离[m] 角度[度]（初值=无障碍，避免首帧 0/0）
float distance_cx, distance_cy;                                 //最近障碍物距离XY
float vel_collision[2];                                         //躲避障碍部分速度
float vel_collision_ENU[2];                                     //躲避障碍部分世界速度
float vel_collision_max = 0.30f;                                //躲避障碍部分速度限幅
float p_xy = 0.5f;                                              //追踪部分位置环P
float vel_track[2];                                             //追踪部分速度
float vel_track_max = 0.25f;                                    //追踪部分速度限幅

//--------------------------------------------输出--------------------------------------------------
std_msgs::Bool flag_collision_avoidance;                        //是否进入避障模式标志位
float vel_sp_ENU[2];                                            //ENU下的总速度
float vel_sp_max = 0.30f;                                       //总速度限幅
float chosen_dir = 0;                                           //本拍选中的机体系方向[度]（调试用）

Pose2D g_pose = {0.0, 0.0, 0.0, 0.0};                           //由节点写入（原来在 template.h 里）


void rotation_yaw(float yaw_angle, float input[2], float output[2])
{
    output[0] = input[0]*cos(yaw_angle) - input[1]*sin(yaw_angle);
    output[1] = input[1]*cos(yaw_angle) + input[0]*sin(yaw_angle);
}


//在 360 个 bin 里找一条可走的射线：离所有点的垂距都 >= R_SAFE，且尽量靠近目标方向
//返回：机体系方向[度]（0 度 = 机头，逆时针为正）；全挡或这一帧没数据返回 -1
float direction_find(float target_x, float target_y, bool* found)
{
    if (found) *found = false;

    const float R_SAFE  = 0.30f;   // 射线到点的最小垂距 [m]（不含机身半宽，近距靠 push() 兜）
    const float STEP    = 5.0f;    // 扫描步长 [度]
    const float HORIZON = 2.5f;    // 视距 [m]，视距外的点不参与判挡

    if (bin_valid <= 0) return -1.0f;   // 这一帧一个点都没有，不能当成"没有障碍"

    float px = static_cast<float>(g_pose.x);
    float py = static_cast<float>(g_pose.y);
    float yaw_deg = static_cast<float>(g_pose.yaw * 180.0 / M_PI);
    if (!isfinite(px) || !isfinite(py) || !isfinite(yaw_deg)) return -1.0f;

    // 目标方位：世界系 atan2 减 yaw，得到机体系角度
    float goal = atan2(target_y - py, target_x - px) * 180.0f / static_cast<float>(M_PI) - yaw_deg;

    // 从目标方向往两边扫：0、+5、-5、+10、-10 …… 第一个不挡的就是选中的方向
    // bin_range[j] 直接就是方向 j[度] 上的最近距离，不需要点的 x/y、atan2、sqrt
    for (int k = 0; k <= (int)(360.0f / STEP); k++)
    {
        for (int side = 0; side < 2; side++)
        {
            if (k == 0 && side == 1) continue;   // k=0 时两边是同一条射线
            float phi = goal + (side == 0 ? STEP * k : -STEP * k);

            bool blocked = false;
            for (int j = 0; j < BIN_NUM; j++)
            {
                float r = bin_range[j];
                if (r >= NO_OBSTACLE) continue;   // 这个方向没点
                if (r > HORIZON)      continue;   // 视距外不管

                float delta = (j - phi) * static_cast<float>(M_PI) / 180.0f;
                if (r * cosf(delta) <= 0.0f) continue;                 // 点在身后
                if (r * fabsf(sinf(delta)) < R_SAFE) { blocked = true; break; }
            }

            if (!blocked) { if (found) *found = true; return phi; }
        }
    }

    return -1.0f;   // 360 度全挡
}

void cal_min_distance()
{
    distance_c = NO_OBSTACLE;
    angle_c    = 0;
    bin_valid  = 0;

    for (int i = range_min; i <= range_max; i++)
    {
        if (i < 0 || i >= BIN_NUM) continue;            //参数写错了就跳过
        if (bin_range[i] >= NO_OBSTACLE) continue;      //这个方向本帧没有点
        bin_valid++;
        if (bin_range[i] < distance_c)
        {
            distance_c = bin_range[i];
            angle_c    = i;
        }
    }
}

// 墙体过滤：整段扇区都有点 => 视为墙（几米长的平面），清空后不参与避障。
// 柱子在 1 m 处只有约 11°、0.35 m 处约 32°，所以默认 45° 的门槛能留下柱子。
void mask_wall_bins()
{
    if (wall_span_deg <= 1.0f) return;                 // 0/负值 = 关闭过滤

    // 找一个空 bin 当起点，避免整圈都有点时把 run 从中间切断
    int base = -1;
    for (int i = 0; i < BIN_NUM; ++i)
    {
        if (bin_range[i] >= NO_OBSTACLE) { base = i; break; }
    }
    if (base < 0) return;                              // 360° 全有点（贴脸），交给 push() 处理

    int run_start = -1, run_len = 0;
    for (int k = 1; k <= BIN_NUM; ++k)
    {
        int b = (base + k) % BIN_NUM;
        bool valid = (bin_range[b] < NO_OBSTACLE);

        if (valid)
        {
            if (run_start < 0) { run_start = b; run_len = 0; }
            ++run_len;
        }
        else if (run_start >= 0)
        {
            if (run_len >= static_cast<int>(wall_span_deg))
            {
                for (int t = 0; t < run_len; ++t)
                    bin_range[(run_start + t) % BIN_NUM] = NO_OBSTACLE;
            }
            run_start = -1;
            run_len = 0;
        }
    }
}

void push()
{    const float D_PUSH = 0.35f;
    if (distance_c < D_PUSH)
    {
        float push_speed = 0.8f * (D_PUSH - distance_c);
        float body[2] = { -cosf(angle_c * static_cast<float>(M_PI) / 180.0f),
                          -sinf(angle_c * static_cast<float>(M_PI) / 180.0f) };
        float dir_enu[2];
        rotation_yaw(static_cast<float>(g_pose.yaw), body, dir_enu);
        vel_sp_ENU[0] = push_speed * dir_enu[0];
        vel_sp_ENU[1] = push_speed * dir_enu[1];
    }
}

//速度函数：给一个选中的方向 dir（机体系，度），算速度并写 vel_sp_ENU（世界系）
void speed_set(float dir)
{
    const float V_MAX    = 0.30f;   // 最大水平速度 [m/s]
    const float V_MIN    = 0.08f;   // 最低爬行速度 [m/s]
    const float D_STOP   = 0.40f;   // 前方距离到 D_STOP 时降到 V_MIN [m]
    const float D_SLOW   = 1.20f;   // 前方距离超过 D_SLOW 时全速 [m]
    const float CORRIDOR = 0.50f;   // 只统计落在 dir 两侧 CORRIDOR 内的点 [m]

    // 1) 沿 dir 这条走廊找最近的点
    float d_front = NO_OBSTACLE;
    for (int j = 0; j < BIN_NUM; j++)
    {
        float r = bin_range[j];
        if (r >= NO_OBSTACLE) continue;

        float delta = (j - dir) * static_cast<float>(M_PI) / 180.0f;
        if (r * cosf(delta) <= 0.0f) continue;             // 点在身后
        if (r * fabsf(sinf(delta)) >= CORRIDOR) continue;  // 不在走廊里
        if (r < d_front) d_front = r;
    }

    // 2) 越近越慢
    float v;
    if (d_front >= D_SLOW)      v = V_MAX;
    else if (d_front <= D_STOP) v = V_MIN;
    else                        v = V_MIN + (V_MAX - V_MIN) * (d_front - D_STOP) / (D_SLOW - D_STOP);

    // 3) 机体系方向转世界系速度
    float body[2] = { cosf(dir * static_cast<float>(M_PI) / 180.0f),
                      sinf(dir * static_cast<float>(M_PI) / 180.0f) };
    float enu[2];
    rotation_yaw(static_cast<float>(g_pose.yaw), body, enu);
    vel_sp_ENU[0] = v * enu[0];
    vel_sp_ENU[1] = v * enu[1];
}

//避障函数（方案二已不调用，保留作对照）
void collision_avoidance(float target_x,float target_y)
{
    //2. 根据最小距离判断：是否启用避障策略
    if (distance_c >= R_outside )
    {
        flag_collision_avoidance.data = false;
    }
    else
    {
        flag_collision_avoidance.data = true;
    }

    //3. 计算追踪速度
    vel_track[0] = p_xy * (target_x - static_cast<float>(g_pose.x));
    vel_track[1] = p_xy * (target_y - static_cast<float>(g_pose.y));

    //速度限幅
    float vel_max = (fabs(vel_track[0])>=fabs(vel_track[1]))?fabs(vel_track[0]):fabs(vel_track[1]);
    if (vel_max > vel_track_max){
        for (int i = 0; i < 2; i++)
        {
            vel_track[i] = vel_track[i] * vel_track_max / vel_max;
        }
    }

    vel_collision[0]= 0;
    vel_collision[1]= 0;

    //4. 避障策略
    if(flag_collision_avoidance.data == true)
    {
        distance_cx = distance_c * cos(angle_c/180*3.1415926);
        distance_cy = distance_c * sin(angle_c/180*3.1415926);

        float F_c = 0;

        //小幅度抑制移动速度
        if(distance_c < R_outside && distance_c > R_inside)
        {
            F_c =  p_R * (R_outside - distance_c);
        }

        //大幅度抑制移动速度
        if(distance_c <= R_inside )
        {
            F_c =  p_R * (R_outside - R_inside) + p_r * (R_inside - distance_c);/*还需要外圈累计的部分*/
        }


        //距离为 0 时"障碍物在哪个方向"没有意义，跳过除法，避免 0/0 = nan
        if (distance_c > 0.01f)
        {
            vel_collision[0] = vel_collision[0] - F_c * distance_cx / distance_c;
            vel_collision[1] = vel_collision[1] - F_c * distance_cy / distance_c;
        }
        //避障速度限幅到设定最大值（需要等比例修改）
        float vel_avoidance_max = (fabs(vel_collision[0])>=fabs(vel_collision[1]))?fabs(vel_collision[0]):fabs(vel_collision[1]);
        if (vel_avoidance_max > vel_collision_max){
            for (int i = 0; i < 2; i++)
            {
                vel_collision[i] = vel_collision[i] * vel_collision_max / vel_avoidance_max;
            }
        }
    }

    //坐标系转换
    rotation_yaw(static_cast<float>(g_pose.yaw), vel_collision, vel_collision_ENU);
    vel_sp_ENU[0] = vel_track[0] + vel_collision_ENU[0];
    vel_sp_ENU[1] = vel_track[1] + vel_collision_ENU[1];

    //速度限幅
    float vel_sp_now_max = (fabs(vel_sp_ENU[0])>=fabs(vel_sp_ENU[1]))?fabs(vel_sp_ENU[0]):fabs(vel_sp_ENU[1]);
    if (vel_sp_now_max > vel_sp_max){
        for (int i = 0; i < 2; i++)
        {
            vel_sp_ENU[i] = vel_sp_ENU[i] * vel_sp_max / vel_sp_now_max;
        }
    }
}

//节点每拍调用：跑方案二的主链路（direction_find + speed_set + push），并给出是否接管
void avoidance_step(float target_x, float target_y, float& vx, float& vy, bool& active)
{
    //没有障碍数据（雷达没发布 / 这一帧全空）：让主控继续用位置控制
    if (bin_valid <= 0)
    {
        vx = 0.0f;
        vy = 0.0f;
        active = false;
        chosen_dir = 0.0f;
        return;
    }

    bool found = false;
    float dir = direction_find(target_x, target_y, &found);
    chosen_dir = dir;

    if (!found)
    {
        // 真的全挡（或这一帧没数据）：原地停，但把 active 置真让主控停下
        vx = 0.0f;
        vy = 0.0f;
        active = true;
        return;
    }

    speed_set(dir);

    //近距离兜底：直接推开，覆盖 speed_set 的结果
    if (distance_c < 0.35f)
    {
        push();
        active = true;
    }
    else
    {
        // 安全圈外仍由主控的位置控制跑（快）；进圈才切速度控制（稳）
        active = (distance_c < R_outside);
    }

    vx = vel_sp_ENU[0];
    vy = vel_sp_ENU[1];
}
