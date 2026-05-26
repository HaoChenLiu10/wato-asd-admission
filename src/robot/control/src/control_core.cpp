#include "control_core.hpp"

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger)
: logger_(logger) {}

geometry_msgs::msg::Twist ControlCore::computeCommand(
  const nav_msgs::msg::Path& path,
  const nav_msgs::msg::Odometry& odom)
{
  geometry_msgs::msg::Twist cmd;

  if (path.poses.empty()) {
    return cmd;
  }

  const double robot_x = odom.pose.pose.position.x;
  const double robot_y = odom.pose.pose.position.y;
  const double robot_yaw = getYawFromQuaternion(odom.pose.pose.orientation);

  const auto& goal_pose = path.poses.back().pose.position;
  const double goal_dx = goal_pose.x - robot_x;
  const double goal_dy = goal_pose.y - robot_y;
  const double distance_to_goal = std::hypot(goal_dx, goal_dy);

  if (distance_to_goal < goal_tolerance_) {
    RCLCPP_INFO(logger_, "Goal reached. Stopping robot.");
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    return cmd;
  }

  int target_index = static_cast<int>(path.poses.size()) - 1;

  for (size_t i = 0; i < path.poses.size(); ++i) {
    const double dx = path.poses[i].pose.position.x - robot_x;
    const double dy = path.poses[i].pose.position.y - robot_y;
    const double dist = std::hypot(dx, dy);

    if (dist >= lookahead_distance_) {
      target_index = static_cast<int>(i);
      break;
    }
  }

  const auto& target = path.poses[target_index].pose.position;

  const double dx = target.x - robot_x;
  const double dy = target.y - robot_y;

  const double target_angle = std::atan2(dy, dx);
  const double angle_error = normalizeAngle(target_angle - robot_yaw);

  cmd.angular.z = angular_gain_ * angle_error;

  if (cmd.angular.z > max_angular_speed_) {
    cmd.angular.z = max_angular_speed_;
  } else if (cmd.angular.z < -max_angular_speed_) {
    cmd.angular.z = -max_angular_speed_;
  }

  // If the robot is facing far away from the path, rotate first.
  if (std::fabs(angle_error) > 0.7) {
    cmd.linear.x = 0.0;
  } else {
    cmd.linear.x = max_linear_speed_ * (1.0 - std::min(std::fabs(angle_error), 0.7) / 0.7);
    if (cmd.linear.x < 0.15) {
      cmd.linear.x = 0.15;
    }
  }

  return cmd;
}

double ControlCore::getYawFromQuaternion(
  const geometry_msgs::msg::Quaternion& q) const
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double ControlCore::normalizeAngle(double angle) const
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }

  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }

  return angle;
}

}