#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "cango_msgs/msg/robot_control.hpp"

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>

class ObstacleSafetyNode : public rclcpp::Node
{
public:
  ObstacleSafetyNode() : Node("obstacle_safety_node")
  {
    this->declare_parameter("cluster_tolerance", 0.25);
    this->declare_parameter("min_cluster_size", 15);
    this->declare_parameter("max_cluster_size", 5000);
    this->declare_parameter("voxel_leaf_size", 0.1);
    this->declare_parameter("path_angle_deg", 20.0);
    this->declare_parameter("z_min", -0.2);
    this->declare_parameter("z_max", 1.5);
    this->declare_parameter("max_detection_range", 3.0);
    this->declare_parameter("score_zero_distance", 0.5);
    this->declare_parameter("score_decay_start_distance", 2.0);

    this->declare_parameter("side_check_dist", 1.2);
    this->declare_parameter("side_hint_value", 0.2);
    this->declare_parameter("side_filter_alpha", 0.1);
    this->declare_parameter("side_jump_threshold", 0.15);
    this->declare_parameter("command_threshold", 0.01);

    cluster_tolerance_ = this->get_parameter("cluster_tolerance").as_double();
    min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();
    max_cluster_size_ = this->get_parameter("max_cluster_size").as_int();
    voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();
    path_angle_deg_ = this->get_parameter("path_angle_deg").as_double();
    z_min_ = this->get_parameter("z_min").as_double();
    z_max_ = this->get_parameter("z_max").as_double();
    max_detection_range_ = this->get_parameter("max_detection_range").as_double();
    score_zero_distance_ = this->get_parameter("score_zero_distance").as_double();
    score_decay_start_distance_ = this->get_parameter("score_decay_start_distance").as_double();

    side_check_dist_ = this->get_parameter("side_check_dist").as_double();
    side_hint_value_ = this->get_parameter("side_hint_value").as_double();
    side_filter_alpha_ = this->get_parameter("side_filter_alpha").as_double();
    side_jump_threshold_ = this->get_parameter("side_jump_threshold").as_double();
    command_threshold_ = this->get_parameter("command_threshold").as_double();

    control_sub_ = this->create_subscription<cango_msgs::msg::RobotControl>(
        "/hand2master", 10,
        std::bind(&ObstacleSafetyNode::control_callback, this, std::placeholders::_1));

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/points_raw", 10,
        std::bind(&ObstacleSafetyNode::lidar_callback, this, std::placeholders::_1));

    safety_pub_ =
        this->create_publisher<std_msgs::msg::Float32MultiArray>("/obs_distance", 10);

    colored_cloud_pub_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/processed_points", 10);

    RCLCPP_INFO(this->get_logger(), "Obstacle Safety Node started.");
  }

private:
  void control_callback(const cango_msgs::msg::RobotControl::SharedPtr msg)
  {
    last_control_ = *msg;

    const double vx = last_control_.linear_speed;
    const double vy = -last_control_.side_speed;
    const double wz = last_control_.ang_speed;

    command_active_ =
        std::abs(vx) > command_threshold_ ||
        std::abs(vy) > command_threshold_ ||
        std::abs(wz) > command_threshold_;

    if (!command_active_)
    {
      filtered_side_hint_ = 0.0f;
      prev_raw_side_hint_ = 0.0f;
    }

    if (vx < -command_threshold_)
    {
      is_reversing_ = true;
      return;
    }

    is_reversing_ = false;

    if (std::abs(vx) > command_threshold_ || std::abs(vy) > command_threshold_)
    {
      last_move_theta_ = std::atan2(vy, vx);
      has_last_move_theta_ = true;
    }
  }

  void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *raw_cloud);

    if (raw_cloud->empty())
    {
      publish_score(1.0, 0.0f);
      return;
    }

    float raw_side_hint = compute_raw_side_hint(raw_cloud);
    float side_hint = filter_side_hint(raw_side_hint);

    if (last_control_.linear_speed < -command_threshold_ || is_reversing_)
    {
      publish_fixed_score(0.5f, 0.0f);
      return;
    }

    if (!has_last_move_theta_)
    {
      publish_score(1.0, side_hint);
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr range_filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    const double max_range_sq = max_detection_range_ * max_detection_range_;

    for (const auto &p : raw_cloud->points)
    {
      if (p.z < z_min_ || p.z > z_max_)
        continue;

      double dist_sq = p.x * p.x + p.y * p.y;

      if (dist_sq > max_range_sq)
        continue;

      range_filtered_cloud->points.push_back(p);
    }

    if (range_filtered_cloud->empty())
    {
      publish_score(1.0, side_hint);
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(range_filtered_cloud);
    vg.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
    vg.filter(*filtered_cloud);

    if (filtered_cloud->empty())
    {
      publish_score(1.0, side_hint);
      return;
    }

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(filtered_cloud);

    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cluster_tolerance_);
    ec.setMinClusterSize(min_cluster_size_);
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(filtered_cloud);
    ec.extract(cluster_indices);

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

    double min_dist = 999.0;

    const double move_theta = last_move_theta_;
    const double path_angle_rad = path_angle_deg_ * M_PI / 180.0;

    for (const auto &indices : cluster_indices)
    {
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*filtered_cloud, indices, centroid);

      double dist = std::sqrt(
          centroid[0] * centroid[0] +
          centroid[1] * centroid[1]);

      double obj_theta = std::atan2(centroid[1], centroid[0]);

      double angle_diff = std::abs(
          std::atan2(std::sin(obj_theta - move_theta),
                     std::cos(obj_theta - move_theta)));

      bool in_path = angle_diff < path_angle_rad;

      if (in_path && dist < min_dist)
      {
        min_dist = dist;
      }

      for (int idx : indices.indices)
      {
        pcl::PointXYZRGB p;
        p.x = filtered_cloud->points[idx].x;
        p.y = filtered_cloud->points[idx].y;
        p.z = filtered_cloud->points[idx].z;

        if (in_path)
        {
          p.r = 255;
          p.g = 0;
          p.b = 0;
        }
        else
        {
          p.r = 0;
          p.g = 255;
          p.b = 255;
        }

        colored_cloud->points.push_back(p);
      }
    }

    publish_score(min_dist, side_hint);

    sensor_msgs::msg::PointCloud2 out_cloud_msg;
    pcl::toROSMsg(*colored_cloud, out_cloud_msg);
    out_cloud_msg.header = msg->header;
    colored_cloud_pub_->publish(out_cloud_msg);
  }

  float compute_raw_side_hint(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud)
  {
    if (!command_active_)
      return 0.0f;

    const double side_check_dist_sq = side_check_dist_ * side_check_dist_;

    bool right_obstacle = false;
    bool left_obstacle = false;

    double min_right_dist = 999.0;
    double min_left_dist = 999.0;

    for (const auto &p : cloud->points)
    {
      if (p.z < z_min_ || p.z > z_max_)
        continue;

      double dist_sq = p.x * p.x + p.y * p.y;

      if (dist_sq > side_check_dist_sq)
        continue;

      double dist = std::sqrt(dist_sq);

      double angle_deg = std::atan2(-p.y, p.x) * 180.0 / M_PI;

      if (angle_deg >= 20.0 && angle_deg <= 120.0)
      {
        right_obstacle = true;
        min_right_dist = std::min(min_right_dist, dist);
      }

      if (angle_deg <= -20.0 && angle_deg >= -120.0)
      {
        left_obstacle = true;
        min_left_dist = std::min(min_left_dist, dist);
      }
    }

    if (right_obstacle && left_obstacle)
    {
      double diff = min_left_dist - min_right_dist;

      if (std::abs(diff) < 0.05)
        return 0.0f;

      if (min_right_dist < min_left_dist)
        return -static_cast<float>(side_hint_value_);

      if (min_left_dist < min_right_dist)
        return static_cast<float>(side_hint_value_);
    }

    return 0.0f;
  }

  float filter_side_hint(float raw_side_hint)
  {
    if (!command_active_)
    {
      filtered_side_hint_ = 0.0f;
      prev_raw_side_hint_ = 0.0f;
      return 0.0f;
    }

    if (std::abs(raw_side_hint - prev_raw_side_hint_) > side_jump_threshold_)
    {
      raw_side_hint = 0.0f;
    }

    filtered_side_hint_ =
        static_cast<float>((1.0 - side_filter_alpha_) * filtered_side_hint_ +
                           side_filter_alpha_ * raw_side_hint);

    if (std::abs(filtered_side_hint_) < 0.03f)
      filtered_side_hint_ = 0.0f;

    prev_raw_side_hint_ = raw_side_hint;

    return filtered_side_hint_;
  }

  void publish_score(double dist, float side_hint)
  {
    float score = 1.0f;

    if (dist >= max_detection_range_)
    {
      score = 1.0f;
    }
    else if (dist <= score_zero_distance_)
    {
      score = 0.0f;
    }
    else
    {
      double total_range = score_decay_start_distance_ - score_zero_distance_;

      double half_point =
          score_zero_distance_ + total_range * 0.5;

      double quarter_point =
          score_zero_distance_ + total_range * 0.25;

      if (dist >= half_point)
      {
        score = 0.8f;
      }
      else if (dist >= quarter_point)
      {
        score = 0.5f;
      }
      else
      {
        score = static_cast<float>(
            0.5 * (dist - score_zero_distance_) /
            (quarter_point - score_zero_distance_));
      }
    }

    publish_fixed_score(score, side_hint);
  }

  void publish_fixed_score(float score, float side_hint)
  {
    auto msg = std_msgs::msg::Float32MultiArray();

    msg.data.clear();
    msg.data.push_back(score);
    msg.data.push_back(side_hint);

    safety_pub_->publish(msg);
  }

  rclcpp::Subscription<cango_msgs::msg::RobotControl>::SharedPtr control_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr safety_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr colored_cloud_pub_;

  cango_msgs::msg::RobotControl last_control_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
  double voxel_leaf_size_;
  double path_angle_deg_;
  double z_min_;
  double z_max_;
  double max_detection_range_;
  double score_zero_distance_;
  double score_decay_start_distance_;

  double side_check_dist_;
  double side_hint_value_;
  double side_filter_alpha_;
  double side_jump_threshold_;
  double command_threshold_;

  double last_move_theta_ = 0.0;
  bool has_last_move_theta_ = false;
  bool is_reversing_ = false;
  bool command_active_ = false;

  float filtered_side_hint_ = 0.0f;
  float prev_raw_side_hint_ = 0.0f;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleSafetyNode>());
  rclcpp::shutdown();
  return 0;
}