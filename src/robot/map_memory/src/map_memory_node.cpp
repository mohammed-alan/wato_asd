#include <cmath>
#include <memory>

#include "map_memory_node.hpp"

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger())),
  last_x_(0.0), last_y_(0.0), current_x_(0.0), current_y_(0.0), current_yaw_(0.0),
  resolution_(0.1), grid_size_(400),
  costmap_updated_(false), should_update_map_(false), map_initialized_(false)
{
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap", 10,
    std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10,
    std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  timer_ = this->create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&MapMemoryNode::updateMap, this));

  initializeGlobalMap();
  RCLCPP_INFO(this->get_logger(), "Map Memory node started");
}

void MapMemoryNode::initializeGlobalMap() {
  global_map_.header.frame_id = "sim_world";
  global_map_.info.resolution = resolution_;
  global_map_.info.width = grid_size_;
  global_map_.info.height = grid_size_;
  global_map_.info.origin.position.x = -(grid_size_ * resolution_) / 2.0;
  global_map_.info.origin.position.y = -(grid_size_ * resolution_) / 2.0;
  global_map_.info.origin.position.z = 0.0;
  global_map_.info.origin.orientation.w = 1.0;
  global_map_.data.assign(grid_size_ * grid_size_, -1); // -1 = unknown
  map_initialized_ = true;
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  latest_costmap_ = *msg;
  costmap_updated_ = true;
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  current_x_ = msg->pose.pose.position.x;
  current_y_ = msg->pose.pose.position.y;

  // Extract yaw from quaternion
  auto& q = msg->pose.pose.orientation;
  current_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  double distance = std::sqrt(std::pow(current_x_ - last_x_, 2) +
                               std::pow(current_y_ - last_y_, 2));

  if (distance >= distance_threshold_) {
    last_x_ = current_x_;
    last_y_ = current_y_;
    should_update_map_ = true;
  }
}

void MapMemoryNode::updateMap() {
  if (should_update_map_ && costmap_updated_) {
    integrateCostmap();
    global_map_.header.stamp = this->get_clock()->now();
    map_pub_->publish(global_map_);
    should_update_map_ = false;
    RCLCPP_INFO(this->get_logger(), "Map updated at position (%.2f, %.2f)", current_x_, current_y_);
  } else {
    // Always publish the map so planner has something to work with
    global_map_.header.stamp = this->get_clock()->now();
    map_pub_->publish(global_map_);
  }
}

void MapMemoryNode::integrateCostmap() {
  int costmap_size = static_cast<int>(latest_costmap_.info.width);
  double costmap_res = latest_costmap_.info.resolution;

  // For each cell in the costmap, transform it into the global map frame
  for (int cy = 0; cy < costmap_size; ++cy) {
    for (int cx = 0; cx < costmap_size; ++cx) {
      int costmap_idx = cy * costmap_size + cx;
      int8_t cost = latest_costmap_.data[costmap_idx];

      if (cost < 0) continue; // skip unknown cells

      // Convert costmap cell to local coordinates (relative to robot)
      double local_x = (cx - costmap_size / 2.0) * costmap_res;
      double local_y = (cy - costmap_size / 2.0) * costmap_res;

      // Rotate by robot's yaw and translate to global frame
      double global_x = current_x_ + local_x * std::cos(current_yaw_) - local_y * std::sin(current_yaw_);
      double global_y = current_y_ + local_x * std::sin(current_yaw_) + local_y * std::cos(current_yaw_);

      // Convert global coordinates to global map grid indices
      int gx = static_cast<int>((global_x - global_map_.info.origin.position.x) / resolution_);
      int gy = static_cast<int>((global_y - global_map_.info.origin.position.y) / resolution_);

      if (gx < 0 || gx >= grid_size_ || gy < 0 || gy >= grid_size_) continue;

      int global_idx = gy * grid_size_ + gx;
      global_map_.data[global_idx] = cost;
    }
  }
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}