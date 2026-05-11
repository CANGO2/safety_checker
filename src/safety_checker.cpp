#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "cango_msgs/msg/robot_control.hpp"

// PCL (Point Cloud Library)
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
    cluster_tolerance_ = this->get_parameter("cluster_tolerance").as_double();
    min_cluster_size_ = this->get_parameter("min_cluster_size").as_int();
    max_cluster_size_ = this->get_parameter("max_cluster_size").as_int();
    voxel_leaf_size_ = this->get_parameter("voxel_leaf_size").as_double();
    path_angle_deg_ = this->get_parameter("path_angle_deg").as_double();
    z_min_ = this->get_parameter("z_min").as_double();
    z_max_ = this->get_parameter("z_max").as_double();

    // --- Subscribers ---
    control_sub_ = this->create_subscription<cango_msgs::msg::RobotControl>(
        "/hand2master", 10, std::bind(&ObstacleSafetyNode::control_callback, this, std::placeholders::_1));

    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar_points", 10, std::bind(&ObstacleSafetyNode::lidar_callback, this, std::placeholders::_1));

    // --- Publishers ---
    safety_pub_ = this->create_publisher<std_msgs::msg::Float32>("/obs_distance", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/robot_direction_marker", 10);
    colored_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/processed_points", 10);

    RCLCPP_INFO(this->get_logger(), "Obstacle Safety Node has been started.");
  }

private:
  void control_callback(const cango_msgs::msg::RobotControl::SharedPtr msg)
  {
    last_control_ = *msg;
    publish_direction_marker();
  }

  void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *raw_cloud);

    if (raw_cloud->empty())
      return;

    // z축 필터링
    pcl::PointCloud<pcl::PointXYZ>::Ptr z_filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto &p : raw_cloud->points)
    {
      if (p.z < z_min_ || p.z > z_max_)
        continue;
      z_filtered_cloud->points.push_back(p);
    }

    // Voxel
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(raw_cloud);
    vg.setLeafSize(voxel_leaf_size_, voxel_leaf_size_, voxel_leaf_size_);
    vg.filter(*filtered_cloud);

    // 유클리드 클러스터링
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(filtered_cloud);

    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cluster_tolerance_); // 25cm 이내의 점들을 하나의 클러스터로 인식
    ec.setMinClusterSize(min_cluster_size_);    // 점이 15개 미만인 작은 노이즈 무시
    ec.setMaxClusterSize(max_cluster_size_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(filtered_cloud);
    ec.extract(cluster_indices);

    // 4. 경로 내 장애물 판단 및 시각화 준비
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    double min_dist = 999.0;

    // 현재 로봇의 이동 방향 (Local 기준)
    double vx = last_control_.linear_speed;
    double vy = last_control_.side_speed;
    double move_theta = std::atan2(vy, vx);
    bool is_moving = (std::abs(vx) > 0.01 || std::abs(vy) > 0.01);

    for (const auto &indices : cluster_indices)
    {
      // 클러스터 중심점 계산
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*filtered_cloud, indices, centroid);

      double dist = std::sqrt(centroid[0] * centroid[0] + centroid[1] * centroid[1]);
      double obj_theta = std::atan2(centroid[1], centroid[0]);

      // 이동 방향과 물체 사이의 각도 차이
      double angle_diff = std::abs(std::atan2(std::sin(obj_theta - move_theta), std::cos(obj_theta - move_theta)));

      // 경로 내 장애물 여부 (진행 방향 기준 +- 20도 이내)
      bool in_path = (is_moving && angle_diff < (20.0 * M_PI / 180.0));

      if (in_path && dist < min_dist)
      {
        min_dist = dist;
      }

      // 시각화용 색상 부여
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
          p.b = 0; // 위험: 빨간색
        }
        else
        {
          p.r = 0;
          p.g = 255;
          p.b = 255; // 안전: 하늘색
        }
        colored_cloud->points.push_back(p);
      }
    }

    // 5. 최종 결과 발행
    publish_score(min_dist);

    sensor_msgs::msg::PointCloud2 out_cloud_msg;
    pcl::toROSMsg(*colored_cloud, out_cloud_msg);
    out_cloud_msg.header = msg->header;
    colored_cloud_pub_->publish(out_cloud_msg);
  }

  void publish_direction_marker()
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "base_link"; // 실제 사용하는 로봇 프레임 아이디로 변경 필요
    marker.header.stamp = this->now();
    marker.ns = "path_arrow";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;

    double vx = last_control_.linear_speed;
    double vy = last_control_.side_speed;
    double yaw = std::atan2(vy, vx);

    marker.pose.position.x = 0.0;
    marker.pose.position.y = 0.0;
    marker.pose.position.z = 0.5; // 바닥에서 0.5m 위에 띄움
    marker.pose.orientation.z = std::sin(yaw / 2.0);
    marker.pose.orientation.w = std::cos(yaw / 2.0);

    marker.scale.x = 1.2; // 화살표 길이
    marker.scale.y = 0.15;
    marker.scale.z = 0.15;
    marker.color.a = 0.8;
    marker.color.r = 0.0;
    marker.color.g = 1.0;
    marker.color.b = 0.0;

    marker_pub_->publish(marker);
  }

  void publish_score(double dist)
  {
    auto msg = std_msgs::msg::Float32();
    if (dist >= 3.0)
      msg.data = 1.0f;
    else if (dist <= 0.5)
      msg.data = 0.0f;
    else
      msg.data = static_cast<float>((dist - 0.5) / 2.5);
    safety_pub_->publish(msg);
  }

  rclcpp::Subscription<cango_msgs::msg::RobotControl>::SharedPtr control_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr safety_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr colored_cloud_pub_;
  cango_msgs::msg::RobotControl last_control_;

  double cluster_tolerance_;
  int min_cluster_size_;
  int max_cluster_size_;
  double voxel_leaf_size_;
  double path_angle_deg_;
  double z_min_;
  double z_max_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleSafetyNode>());
  rclcpp::shutdown();
  return 0;
}