// 柱子（障碍物）感知节点：把雷达数据聚类成"柱子"，输出 PoseArray。
// 输入二选一：/laser/scan (LaserScan) 或 /cloud_registered (PointCloud2)，由 ~input_type 决定。
// 输出：/obstacle_pillars (geometry_msgs/PoseArray)，坐标系默认世界系（~world_frame=true）。
// 原版（pillar_perception_clean.cpp）只支持 LaserScan、输出在激光系，这里加了点云分支与世界系，
// 其余分组逻辑保持不变，方便后续替换成更复杂的聚类。
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseArray.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>

static ros::Publisher g_pub;

static double g_max_range  = 5.0;
static int    g_min_points = 3;
static int    g_wall_span  = 45;   // 连续这么多度都有点 => 墙，丢掉（0 = 不过滤）
static bool   g_world_frame = true;

static bool   g_have_pose = false;
static double g_px = 0.0, g_py = 0.0, g_yaw = 0.0;

static void poseCb(const nav_msgs::Odometry::ConstPtr& msg)
{
    g_px = msg->pose.pose.position.x;
    g_py = msg->pose.pose.position.y;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    double r, p, y;
    tf2::Matrix3x3(q).getRPY(r, p, y);
    g_yaw = y;
    g_have_pose = true;
}

static void pushPillar(double bearing_rad, double range,
                       geometry_msgs::PoseArray& pillars)
{
    geometry_msgs::Pose pose;
    pose.orientation.w = 1.0;
    if (g_world_frame && g_have_pose)
    {
        pose.position.x = g_px + range * std::cos(g_yaw + bearing_rad);
        pose.position.y = g_py + range * std::sin(g_yaw + bearing_rad);
    }
    else
    {
        pose.position.x = range * std::cos(bearing_rad);
        pose.position.y = range * std::sin(bearing_rad);
    }
    pose.position.z = 0.0;
    pillars.poses.push_back(pose);
}

// 连续有效 bin 的分组逻辑（与 pillar_perception_clean.cpp 一致）
static void scanCb(const sensor_msgs::LaserScan::ConstPtr& msg)
{
    geometry_msgs::PoseArray pillars;
    pillars.header = msg->header;
    pillars.header.frame_id = "world";

    bool grouping = false;
    int  start = 0, count = 0;
    double min_r = 0.0;

    auto flush = [&]() {
        // count 约等于角宽（度）：柱子 0.2 m 粗，1 m 外约 11°；墙是几米长的平面，一扫几十度
        bool is_wall = (g_wall_span > 0 && count >= g_wall_span);
        if (count >= g_min_points && !is_wall)
        {
            double angle = msg->angle_min + (start + count / 2.0) * msg->angle_increment;
            pushPillar(angle, min_r, pillars);
        }
    };

    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
        double r = msg->ranges[i];
        bool valid = std::isfinite(r) && r > msg->range_min && r <= g_max_range;

        if (valid)
        {
            if (!grouping) { grouping = true; start = static_cast<int>(i); count = 0; min_r = r; }
            ++count;
            if (r < min_r) min_r = r;
        }
        else if (grouping)
        {
            flush();
            grouping = false;
        }
    }
    if (grouping) flush();

    g_pub.publish(pillars);
}

// 点云版本：按 1 度分箱取最近点，再把连续非空 bin 合并成柱子
static void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    const int BINS = 360;
    std::vector<double> bin_min(BINS, 1e9);

    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    for (size_t i = 0; i < cloud.points.size(); ++i)
    {
        double x = cloud.points[i].x, y = cloud.points[i].y, z = cloud.points[i].z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

        double dx = x - g_px, dy = y - g_py;
        double r = std::sqrt(dx * dx + dy * dy);
        if (r <= 0.05 || r > g_max_range) continue;

        double bearing = std::atan2(dy, dx) - g_yaw;
        int bin = static_cast<int>((bearing * 180.0 / M_PI) + 720.0) % BINS;
        if (r < bin_min[bin]) bin_min[bin] = r;
    }

    geometry_msgs::PoseArray pillars;
    pillars.header = msg->header;
    pillars.header.frame_id = "world";

    int start = -1, count = 0;
    double min_r = 1e9;
    auto flush = [&]() {
        bool is_wall = (g_wall_span > 0 && count >= g_wall_span);
        if (count >= g_min_points && !is_wall)
        {
            double bearing = ((start + count / 2.0) - 180.0) * M_PI / 180.0;
            pushPillar(bearing, min_r, pillars);
        }
    };

    for (int k = 0; k < BINS; ++k)
    {
        if (bin_min[k] < 1e8)
        {
            if (start < 0) { start = k; count = 0; min_r = bin_min[k]; }
            ++count;
            if (bin_min[k] < min_r) min_r = bin_min[k];
        }
        else if (start >= 0)
        {
            flush();
            start = -1;
            count = 0;
            min_r = 1e9;
        }
    }
    if (start >= 0) flush();

    g_pub.publish(pillars);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "pillar_perception");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    std::string input_type = "scan";
    std::string scan_topic = "/laser/scan";
    std::string cloud_topic = "/cloud_registered";
    std::string pub_topic  = "/obstacle_pillars";

    pnh.param("input_type",  input_type,  input_type);
    pnh.param("scan_topic",  scan_topic,  scan_topic);
    pnh.param("cloud_topic", cloud_topic, cloud_topic);
    pnh.param("pub_topic",   pub_topic,   pub_topic);
    pnh.param("max_range",   g_max_range, g_max_range);
    pnh.param("min_points",  g_min_points, g_min_points);
    pnh.param("wall_span_deg", g_wall_span, g_wall_span);
    pnh.param("world_frame", g_world_frame, g_world_frame);

    g_pub = nh.advertise<geometry_msgs::PoseArray>(pub_topic, 10);
    ros::Subscriber pose_sub = nh.subscribe("/mavros/local_position/odom", 10, poseCb);

    ros::Subscriber sub;
    if (input_type == "cloud")
        sub = nh.subscribe(cloud_topic, 1, cloudCb);
    else
        sub = nh.subscribe(scan_topic, 1, scanCb);

    ROS_INFO("pillar_perception ready: %s (%s) -> %s", input_type.c_str(),
             (input_type == "cloud" ? cloud_topic : scan_topic).c_str(), pub_topic.c_str());
    ros::spin();
    return 0;
}

