#include <cmath>
#include <memory>

#include "planner_node.hpp"

PlannerNode::PlannerNode() : Node("planner"), planner_(robot::PlannerCore(this->get_logger())),
  state_(State::WAITING_FOR_GOAL), goal_received_(false), map_received_(false)
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));

  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));

  RCLCPP_INFO(this->get_logger(), "Planner node started");
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  current_map_ = *msg;
  map_received_ = true;
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    planPath();
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
  goal_ = *msg;
  goal_received_ = true;
  state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
  RCLCPP_INFO(this->get_logger(), "New goal received: (%.2f, %.2f)", goal_.point.x, goal_.point.y);
  planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_pose_ = msg->pose.pose;
}

void PlannerNode::timerCallback() {
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    if (goalReached()) {
      RCLCPP_INFO(this->get_logger(), "Goal reached!");
      state_ = State::WAITING_FOR_GOAL;
    } else {
      planPath();
    }
  }
}

bool PlannerNode::goalReached() {
  double dx = goal_.point.x - robot_pose_.position.x;
  double dy = goal_.point.y - robot_pose_.position.y;
  return std::sqrt(dx * dx + dy * dy) < 0.5;
}

CellIndex PlannerNode::worldToGrid(double wx, double wy) {
  int gx = static_cast<int>((wx - current_map_.info.origin.position.x) / current_map_.info.resolution);
  int gy = static_cast<int>((wy - current_map_.info.origin.position.y) / current_map_.info.resolution);
  return CellIndex(gx, gy);
}

geometry_msgs::msg::PoseStamped PlannerNode::gridToWorld(const CellIndex& idx) {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "sim_world";
  pose.header.stamp = this->get_clock()->now();
  pose.pose.position.x = idx.x * current_map_.info.resolution + current_map_.info.origin.position.x;
  pose.pose.position.y = idx.y * current_map_.info.resolution + current_map_.info.origin.position.y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

bool PlannerNode::isValid(const CellIndex& idx, int width, int height) {
  return idx.x >= 0 && idx.x < width && idx.y >= 0 && idx.y < height;
}

bool PlannerNode::isTraversable(const CellIndex& idx) {
  int width = static_cast<int>(current_map_.info.width);
  int height = static_cast<int>(current_map_.info.height);
  if (!isValid(idx, width, height)) return false;
  int cell = current_map_.data[idx.y * width + idx.x];
  return cell >= 0 && cell < 25; // treat cells with cost >= 50 as obstacles
}

std::vector<CellIndex> PlannerNode::getNeighbors(const CellIndex& idx) {
  return {
    CellIndex(idx.x+1, idx.y),
    CellIndex(idx.x-1, idx.y),
    CellIndex(idx.x, idx.y+1),
    CellIndex(idx.x, idx.y-1),
    CellIndex(idx.x+1, idx.y+1),
    CellIndex(idx.x-1, idx.y-1),
    CellIndex(idx.x+1, idx.y-1),
    CellIndex(idx.x-1, idx.y+1),
  };
}

double PlannerNode::heuristic(const CellIndex& a, const CellIndex& b) {
  return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
}

std::vector<CellIndex> PlannerNode::runAStar(const CellIndex& start, const CellIndex& goal) {
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;

  g_score[start] = 0.0;
  open_set.push(AStarNode(start, heuristic(start, goal)));

  int width = static_cast<int>(current_map_.info.width);
  int height = static_cast<int>(current_map_.info.height);

  while (!open_set.empty()) {
    CellIndex current = open_set.top().index;
    open_set.pop();

    if (current == goal) {
      // Reconstruct path
      std::vector<CellIndex> path;
      while (current != start) {
        path.push_back(current);
        current = came_from[current];
      }
      path.push_back(start);
      std::reverse(path.begin(), path.end());
      return path;
    }

    for (auto& neighbor : getNeighbors(current)) {
      if (!isValid(neighbor, width, height)) continue;
      if (!isTraversable(neighbor)) continue;

      double tentative_g = g_score[current] + heuristic(current, neighbor);

      if (g_score.find(neighbor) == g_score.end() || tentative_g < g_score[neighbor]) {
        g_score[neighbor] = tentative_g;
        double f = tentative_g + heuristic(neighbor, goal);
        came_from[neighbor] = current;
        open_set.push(AStarNode(neighbor, f));
      }
    }
  }

  return {}; // no path found
}

void PlannerNode::planPath() {
  if (!goal_received_ || !map_received_ || current_map_.data.empty()) {
    RCLCPP_WARN(this->get_logger(), "Cannot plan: missing map or goal");
    return;
  }

  CellIndex start = worldToGrid(robot_pose_.position.x, robot_pose_.position.y);
  CellIndex goal  = worldToGrid(goal_.point.x, goal_.point.y);

  int width  = static_cast<int>(current_map_.info.width);
  int height = static_cast<int>(current_map_.info.height);

  if (!isValid(start, width, height) || !isValid(goal, width, height)) {
    RCLCPP_WARN(this->get_logger(), "Start or goal is outside the map");
    return;
  }

  auto cell_path = runAStar(start, goal);

  if (cell_path.empty()) {
    RCLCPP_WARN(this->get_logger(), "A* found no path");
    return;
  }

  nav_msgs::msg::Path path;
  path.header.stamp = this->get_clock()->now();
  path.header.frame_id = "sim_world";

  for (auto& cell : cell_path) {
    path.poses.push_back(gridToWorld(cell));
  }

  path_pub_->publish(path);
  RCLCPP_INFO(this->get_logger(), "Path published with %zu waypoints", path.poses.size());
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}