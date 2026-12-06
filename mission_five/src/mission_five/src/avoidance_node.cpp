// 避障节点：把 avoidance_core 的算法跑成一个 ROS 节点。
// 只做"读数 -> 调算法 -> 发速度"，不做解锁/切模式（这些归主控）。
// 输入二选一：/cloud_registered (PointCloud2) 或 /laser/scan (LaserScan)，由 input_type 决定。
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/LaserScan.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Point.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "avoidance_core.h"

static ros::Publisher g_pub_vel, g_pub_active, g_pub_dist;
static float g_target_x = 0.0f, g_target_y = 0.0f;
static bool  g_have_pose = false;
static bool  g_enabled = true;      // 手动开关：由 /mission/avoid_enable 控制（latched）
static bool  g_no_data_warned = false;

static void poseCb(const nav_msgs::Odometry::ConstPtr& msg)
{
    g_pose.x = msg->pose.pose.position.x;
    g_pose.y = msg->pose.pose.position.y;
    g_pose.z = msg->pose.pose.position.z;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    g_pose.yaw = yaw;
    g_have_pose = true;
}

static void enableCb(const std_msgs::Bool::ConstPtr& msg)
{
    g_enabled = msg->data;
    ROS_INFO("avoidance_node: %s", g_enabled ? "已启用（手动）" : "已停用（手动）");
}

static void clearBins()
{
    for (int i = 0; i < BIN_NUM; ++i) bin_range[i] = NO_OBSTACLE;
}

// 点云版本：只留与机体同高的水平切片（和 avoidance.h 里的 cloud_cb 一致）
static void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    clearBins();

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);
    if (cloud.points.empty() || !g_have_pose)
    {
        cal_min_distance();
        return;
    }

    float px = static_cast<float>(g_pose.x);
    float py = static_cast<float>(g_pose.y);
    float pz = static_cast<float>(g_pose.z);
    float yaw_degree = static_cast<float>(g_pose.yaw * 180.0 / M_PI);

    for (size_t i = 0; i < cloud.points.size(); ++i)
    {
        float x = cloud.points[i].x, y = cloud.points[i].y, z = cloud.points[i].z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        if (fabs(z - pz) > z_band) continue;

        float dx = x - px, dy = y - py;
        float r = sqrt(dx * dx + dy * dy);
        if (r < min_obstacle_range || r > max_obstacle_range) continue;

        float bearing = atan2(dy, dx) * 180.0f / static_cast<float>(M_PI) - yaw_degree;
        while (bearing < 0) bearing += 360.0f;
        while (bearing >= 360.0f) bearing -= 360.0f;

        int bin = static_cast<int>(bearing);
        if (bin < 0) bin = 0;
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;
        if (r < bin_range[bin]) bin_range[bin] = r;
    }

    mask_wall_bins();   // 先把墙整段清掉，只留柱子
    cal_min_distance();
}

// 激光版本：激光装在机体正前方、0 度朝机头，索引即方位角
static void scanCb(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    clearBins();
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
        float r = msg->ranges[i];
        if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) continue;

        float bearing = (msg->angle_min + static_cast<float>(i) * msg->angle_increment) * 180.0f / static_cast<float>(M_PI);
        while (bearing < 0) bearing += 360.0f;
        while (bearing >= 360.0f) bearing -= 360.0f;

        int bin = static_cast<int>(bearing);
        if (bin < 0) bin = 0;
        if (bin >= BIN_NUM) bin = BIN_NUM - 1;
        if (r < bin_range[bin]) bin_range[bin] = r;
    }

    mask_wall_bins();   // 先把墙整段清掉，只留柱子
    cal_min_distance();
}

static void targetCb(const geometry_msgs::Point::ConstPtr& msg)
{
    g_target_x = static_cast<float>(msg->x);
    g_target_y = static_cast<float>(msg->y);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "avoidance_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::string input_type = "scan";
    std::string cloud_topic = "/cloud_registered";
    std::string scan_topic  = "/laser/scan";
    double rate_hz = 20.0;

    pnh.param("input_type",  input_type,  input_type);
    pnh.param("cloud_topic", cloud_topic, cloud_topic);
    pnh.param("scan_topic",  scan_topic,  scan_topic);
    pnh.param("rate",        rate_hz,     rate_hz);
    pnh.param("target_x",    g_target_x,  g_target_x);
    pnh.param("target_y",    g_target_y,  g_target_y);

    pnh.param("R_outside",         R_outside,         R_outside);
    pnh.param("R_inside",          R_inside,          R_inside);
    pnh.param("p_xy",              p_xy,              p_xy);
    pnh.param("p_R",               p_R,               p_R);
    pnh.param("p_r",               p_r,               p_r);
    pnh.param("vel_track_max",     vel_track_max,     vel_track_max);
    pnh.param("vel_collision_max", vel_collision_max, vel_collision_max);
    pnh.param("vel_sp_max",        vel_sp_max,        vel_sp_max);
    pnh.param("range_min",         range_min,         range_min);
    pnh.param("range_max",         range_max,         range_max);
    pnh.param("z_band",            z_band,            z_band);
    pnh.param("min_obstacle_range", min_obstacle_range, min_obstacle_range);
    pnh.param("max_obstacle_range", max_obstacle_range, max_obstacle_range);
    pnh.param("wall_span_deg",      wall_span_deg,      wall_span_deg);
    pnh.param("enabled",            g_enabled,          g_enabled);

    ros::Subscriber pose_sub = nh.subscribe("/mavros/local_position/odom", 10, poseCb);
    ros::Subscriber target_sub = nh.subscribe("/mission/avoid_target", 1, targetCb);
    ros::Subscriber enable_sub = nh.subscribe("/mission/avoid_enable", 1, enableCb);
    ros::Subscriber input_sub;
    if (input_type == "cloud")
        input_sub = nh.subscribe(cloud_topic, 1, cloudCb);
    else
        input_sub = nh.subscribe(scan_topic, 1, scanCb);

    g_pub_vel    = nh.advertise<geometry_msgs::Twist>("/mission/avoid_velocity", 10);
    g_pub_active = nh.advertise<std_msgs::Bool>("/mission/avoid_active", 10, true);
    g_pub_dist   = nh.advertise<std_msgs::Float32>("/mission/avoid_distance", 10);

    ROS_INFO("avoidance_node: input_type=%s topic=%s", input_type.c_str(),
             (input_type == "cloud" ? cloud_topic : scan_topic).c_str());

    ros::Rate rate(rate_hz);
    while (ros::ok())
    {
        ros::spinOnce();
        if (!g_have_pose)
        {
            rate.sleep();
            continue;
        }

        // 手动开关关闭：不发速度、不接管（主控继续位置控制）
        if (!g_enabled)
        {
            geometry_msgs::Twist stop;
            g_pub_vel.publish(stop);
            std_msgs::Bool act;
            act.data = false;
            g_pub_active.publish(act);
            rate.sleep();
            continue;
        }

        // 方案二主链路：direction_find -> speed_set（近距离 push 兜底）
        float vx = 0.0f, vy = 0.0f;
        bool  active = false;
        avoidance_step(g_target_x, g_target_y, vx, vy, active);

        geometry_msgs::Twist cmd;
        cmd.linear.x = vx;
        cmd.linear.y = vy;
        g_pub_vel.publish(cmd);

        std_msgs::Bool act;
        act.data = active;
        g_pub_active.publish(act);

        std_msgs::Float32 dist;
        dist.data = distance_c;
        g_pub_dist.publish(dist);

        rate.sleep();
    }
    return 0;
}

