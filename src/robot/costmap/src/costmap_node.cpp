#include <chrono>
#include <memory>
#include <cmath>
#include <vector>

#include "costmap_node.hpp"

CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
  resolution_ = 0.1;
  grid_size_ = 200;
  inflation_radius_ = 1.2;
  max_cost_ = 90;

  lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar", 10,
    std::bind(&CostmapNode::laserCallback, this, std::placeholders::_1));

  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

  RCLCPP_INFO(this->get_logger(), "Costmap node started");
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
  std::vector<std::vector<int>> grid;
  initializeCostmap(grid);

  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    double range = scan->ranges[i];
    if (range > scan->range_min && range < scan->range_max) {
      double angle = scan->angle_min + i * scan->angle_increment;
      int x_grid, y_grid;
      convertToGrid(range, angle, x_grid, y_grid);
      markObstacle(grid, x_grid, y_grid);
    }
  }

  inflateObstacles(grid);
  publishCostmap(grid);
}

void CostmapNode::initializeCostmap(std::vector<std::vector<int>>& grid) {
  grid.assign(grid_size_, std::vector<int>(grid_size_, 0));
}

void CostmapNode::convertToGrid(double range, double angle, int& x_grid, int& y_grid) {
  double x = range * std::cos(angle);
  double y = range * std::sin(angle);
  int center = grid_size_ / 2;
  x_grid = static_cast<int>(x / resolution_) + center;
  y_grid = static_cast<int>(y / resolution_) + center;
}

void CostmapNode::markObstacle(std::vector<std::vector<int>>& grid, int x, int y) {
  if (x >= 0 && x < grid_size_ && y >= 0 && y < grid_size_) {
    grid[x][y] = 100;
  }
}

void CostmapNode::inflateObstacles(std::vector<std::vector<int>>& grid) {
  int inflation_cells = static_cast<int>(inflation_radius_ / resolution_);

  std::vector<std::pair<int,int>> obstacles;
  for (int x = 0; x < grid_size_; ++x) {
    for (int y = 0; y < grid_size_; ++y) {
      if (grid[x][y] == 100) {
        obstacles.push_back({x, y});
      }
    }
  }

  for (auto& [ox, oy] : obstacles) {
    for (int dx = -inflation_cells; dx <= inflation_cells; ++dx) {
      for (int dy = -inflation_cells; dy <= inflation_cells; ++dy) {
        int nx = ox + dx;
        int ny = oy + dy;

        if (nx < 0 || nx >= grid_size_ || ny < 0 || ny >= grid_size_) continue;
        if (grid[nx][ny] == 100) continue;

        double distance = std::sqrt(dx * dx + dy * dy) * resolution_;
        if (distance > inflation_radius_) continue;

        int cost = static_cast<int>(max_cost_ * (1.0 - distance / inflation_radius_));
        if (cost > grid[nx][ny]) {
          grid[nx][ny] = cost;
        }
      }
    }
  }
}

void CostmapNode::publishCostmap(const std::vector<std::vector<int>>& grid) {
  nav_msgs::msg::OccupancyGrid msg;

  msg.header.stamp = this->get_clock()->now();
  msg.header.frame_id = "robot/chassis/lidar";

  msg.info.resolution = resolution_;
  msg.info.width = grid_size_;
  msg.info.height = grid_size_;
  msg.info.origin.position.x = -(grid_size_ * resolution_) / 2.0;
  msg.info.origin.position.y = -(grid_size_ * resolution_) / 2.0;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data.resize(grid_size_ * grid_size_);
  for (int x = 0; x < grid_size_; ++x) {
    for (int y = 0; y < grid_size_; ++y) {
      msg.data[y * grid_size_ + x] = static_cast<int8_t>(grid[x][y]);
    }
  }

  costmap_pub_->publish(msg);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}