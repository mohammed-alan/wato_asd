#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

#include "costmap_core.hpp"

class CostmapNode : public rclcpp::Node {
  public:
    CostmapNode();

  private:
    robot::CostmapCore costmap_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;

    // Costmap parameters
    double resolution_;       // meters per cell
    int grid_size_;           // number of cells in each direction
    double inflation_radius_; // meters
    int max_cost_;

    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan);
    void initializeCostmap(std::vector<std::vector<int>>& grid);
    void convertToGrid(double range, double angle, int& x_grid, int& y_grid);
    void markObstacle(std::vector<std::vector<int>>& grid, int x, int y);
    void inflateObstacles(std::vector<std::vector<int>>& grid);
    void publishCostmap(const std::vector<std::vector<int>>& grid);
};

#endif