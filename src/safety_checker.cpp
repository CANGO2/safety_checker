#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "cango_msgs/msg/robot_control.hpp"
#ifdef SAFETY_CHECKER_COMPOSITION_BUILD
#include "rclcpp_components/register_node_macro.hpp"
#endif

// PCL
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>

class ObstacleSafetyNode : public rclcpp::Node
{
public:
  explicit ObstacleSafetyNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
      : Node("obstacle_safety_node", options)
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
    const double threshold = 0.01;

    // 직진/후진/좌우/회전 중 하나라도 조종 중이면 true
    command_active_ =
        std::abs(vx) > threshold ||
        std::abs(vy) > threshold ||
        std::abs(wz) > threshold;

    if (vx < -threshold)
    {
      is_reversing_ = true;
      return;
    }

    is_reversing_ = false;

    if (std::abs(vx) > threshold || std::abs(vy) > threshold)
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

    float side_hint = compute_side_hint(raw_cloud);

    // 후진 중이면 장애물 상관없이 전진 제한 점수는 0.5
    // 좌우 회피 힌트는 의미 없으므로 0.0
    if (last_control_.linear_speed < -0.01 || is_reversing_)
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

  float compute_side_hint(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud)
  {
    // 조종 입력이 없으면 자동 방향정렬 힌트 안 보냄
    if (!command_active_)
      return 0.0f;

    const double side_check_dist = 0.5;
    const double side_check_dist_sq = side_check_dist * side_check_dist;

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

      // 로봇 전방 x축 기준.
      // 오른쪽을 +각도, 왼쪽을 -각도로 보기 위해 -y 사용.
      double angle_deg = std::atan2(-p.y, p.x) * 180.0 / M_PI;

      // 오른쪽 20도 ~ 120도
      if (angle_deg >= 20.0 && angle_deg <= 120.0)
      {
        right_obstacle = true;
        min_right_dist = std::min(min_right_dist, dist);
      }

      // 왼쪽 -20도 ~ -120도
      if (angle_deg <= -20.0 && angle_deg >= -120.0)
      {
        left_obstacle = true;
        min_left_dist = std::min(min_left_dist, dist);
      }
    }

    if (right_obstacle && left_obstacle)
    {
      if (min_right_dist < min_left_dist)
        return -0.2f;  // 오른쪽이 더 가까움 → 왼쪽으로 회피

      if (min_left_dist < min_right_dist)
        return 0.2f;   // 왼쪽이 더 가까움 → 오른쪽으로 회피

      return 0.0f;
    }

    if (right_obstacle)
      return -0.2f;

    if (left_obstacle)
      return 0.2f;

    return 0.0f;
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

  double last_move_theta_ = 0.0;
  bool has_last_move_theta_ = false;
  bool is_reversing_ = false;

  // 사용자가 조종 중일 때만 side_hint 허용
  bool command_active_ = false;
};

#ifndef SAFETY_CHECKER_COMPOSITION_BUILD
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleSafetyNode>());
  rclcpp::shutdown();
  return 0;
}
#endif

#ifdef SAFETY_CHECKER_COMPOSITION_BUILD
RCLCPP_COMPONENTS_REGISTER_NODE(ObstacleSafetyNode)
#endif
