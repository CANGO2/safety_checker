#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "cango_msgs/msg/robot_control.hpp"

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

    cluster_tolerance_ = this->get_parameter("cluster_tolerance").as_double();
    min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();
    max_cluster_size_ = this->get_parameter("max_cluster_size").as_int();
    voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();
    path_angle_deg_ = this->get_parameter("path_angle_deg").as_double();
    z_min_ = this->get_parameter("z_min").as_double();
    z_max_ = this->get_parameter("z_max").as_double();
    max_detection_range_ = this->get_parameter("max_detection_range").as_double();
    score_zero_distance_ =
        this->get_parameter("score_zero_distance").as_double();

    score_decay_start_distance_ =
        this->get_parameter("score_decay_start_distance").as_double();

    control_sub_ = this->create_subscription<cango_msgs::msg::RobotControl>(
        "/hand2master", 10,
        std::bind(&ObstacleSafetyNode::control_callback, this, std::placeholders::_1));

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/points_raw", 10,
        std::bind(&ObstacleSafetyNode::lidar_callback, this, std::placeholders::_1));

    safety_pub_ = this->create_publisher<std_msgs::msg::Float32>("/obs_distance", 10);
    colored_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/processed_points", 10);

    RCLCPP_INFO(this->get_logger(), "Obstacle Safety Node started without marker.");
  }

private:
  void control_callback(const cango_msgs::msg::RobotControl::SharedPtr msg)
  {
    last_control_ = *msg;
  }

  void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *raw_cloud);

    if (raw_cloud->empty())
      return;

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
      publish_score(999.0);
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(range_filtered_cloud);
    vg.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
    vg.filter(*filtered_cloud);

    if (filtered_cloud->empty())
    {
      publish_score(999.0);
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

    double vx = last_control_.linear_speed;
    double vy = -last_control_.side_speed;
    double move_theta = std::atan2(vy, vx);

    bool is_moving = (std::abs(vx) > 0.01 || std::abs(vy) > 0.01);

    double path_angle_rad = path_angle_deg_ * M_PI / 180.0;

    for (const auto &indices : cluster_indices)
    {
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*filtered_cloud, indices, centroid);

      double dist = std::sqrt(centroid[0] * centroid[0] + centroid[1] * centroid[1]);
      double obj_theta = std::atan2(centroid[1], centroid[0]);

      double angle_diff = std::abs(
          std::atan2(std::sin(obj_theta - move_theta),
                     std::cos(obj_theta - move_theta)));

      bool in_path = (is_moving && angle_diff < path_angle_rad);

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
    if(!is_moving){publish_score(0.0);}
    else {publish_score(min_dist);}

    sensor_msgs::msg::PointCloud2 out_cloud_msg;
    pcl::toROSMsg(*colored_cloud, out_cloud_msg);
    out_cloud_msg.header = msg->header;
    colored_cloud_pub_->publish(out_cloud_msg);
  }

  void publish_score(double dist)
  {
    auto msg = std_msgs::msg::Float32();

    if (dist >= max_detection_range_)
      msg.data = 1.0f;
    else if (dist <= score_zero_distance_)
      msg.data = 0.0f;
    else if (dist >= score_decay_start_distance_)
      msg.data = 1.0f;
    else
      msg.data = static_cast<float>((dist - score_zero_distance_) / (score_decay_start_distance_ - score_zero_distance_));

    safety_pub_->publish(msg);
  }

  rclcpp::Subscription<cango_msgs::msg::RobotControl>::SharedPtr control_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr safety_pub_;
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
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleSafetyNode>());
  rclcpp::shutdown();
  return 0;
}