#include "control_node.hpp"

ControlNode::ControlNode() : Node("control"), control_(robot::ControlCore(this->get_logger())) {
  lookahead_distance_ = 1.0;
  goal_tolerance_     = 0.5;
  linear_speed_       = 0.5;

  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 10,
    [this](const nav_msgs::msg::Path::SharedPtr msg) { current_path_ = msg; });

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) { robot_odom_ = msg; });

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    [this]() { controlLoop(); });

  RCLCPP_INFO(this->get_logger(), "Control node started");
}

void ControlNode::controlLoop() {
  if (!current_path_ || !robot_odom_) return;

  if (current_path_->poses.empty()) {
    // Stop the robot
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return;
  }

  // Stop if we've reached the final goal
  if (goalReached()) {
    RCLCPP_INFO(this->get_logger(), "Goal reached, stopping.");
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    current_path_ = nullptr;
    return;
  }

  auto lookahead = findLookaheadPoint();
  if (!lookahead) {
    // No lookahead found, stop
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
    return;
  }

  auto cmd_vel = computeVelocity(*lookahead);
  cmd_vel_pub_->publish(cmd_vel);
}

bool ControlNode::goalReached() {
  const auto& goal = current_path_->poses.back();
  double dist = computeDistance(
    robot_odom_->pose.pose.position,
    goal.pose.position);
  return dist < goal_tolerance_;
}

std::optional<geometry_msgs::msg::PoseStamped> ControlNode::findLookaheadPoint() {
  const auto& robot_pos = robot_odom_->pose.pose.position;

  // Walk along the path and find the first point beyond lookahead_distance_
  for (const auto& pose : current_path_->poses) {
    double dist = computeDistance(robot_pos, pose.pose.position);
    if (dist >= lookahead_distance_) {
      return pose;
    }
  }

  // If no point is beyond lookahead distance, return the last point
  return current_path_->poses.back();
}

geometry_msgs::msg::Twist ControlNode::computeVelocity(
  const geometry_msgs::msg::PoseStamped& target)
{
  geometry_msgs::msg::Twist cmd_vel;

  double robot_x   = robot_odom_->pose.pose.position.x;
  double robot_y   = robot_odom_->pose.pose.position.y;
  double robot_yaw = extractYaw(robot_odom_->pose.pose.orientation);

  double target_x = target.pose.position.x;
  double target_y = target.pose.position.y;

  // Vector from robot to target in global frame
  double dx = target_x - robot_x;
  double dy = target_y - robot_y;

  // Transform to robot's local frame
  double local_x =  dx * std::cos(robot_yaw) + dy * std::sin(robot_yaw);
  double local_y = -dx * std::sin(robot_yaw) + dy * std::cos(robot_yaw);

  double dist = std::sqrt(local_x * local_x + local_y * local_y);
  if (dist < 1e-6) return cmd_vel;

  // Pure pursuit curvature: kappa = 2 * local_y / dist^2
  double curvature = 2.0 * local_y / (dist * dist);

  cmd_vel.linear.x  = linear_speed_;
  cmd_vel.angular.z = linear_speed_ * curvature;

  return cmd_vel;
}

double ControlNode::computeDistance(
  const geometry_msgs::msg::Point& a,
  const geometry_msgs::msg::Point& b)
{
  return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
}

double ControlNode::extractYaw(const geometry_msgs::msg::Quaternion& quat) {
  return std::atan2(
    2.0 * (quat.w * quat.z + quat.x * quat.y),
    1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z));
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}