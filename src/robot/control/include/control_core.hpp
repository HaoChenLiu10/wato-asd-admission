#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include <cmath>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"

namespace robot
{

class ControlCore {
  public:
    explicit ControlCore(const rclcpp::Logger& logger);

    geometry_msgs::msg::Twist computeCommand(
      const nav_msgs::msg::Path& path,
      const nav_msgs::msg::Odometry& odom);

  private:
    rclcpp::Logger logger_;

    double max_linear_speed_ = 0.5;
    double max_angular_speed_ = 1.5;
    double angular_gain_ = 1.8;
    double lookahead_distance_ = 0.8;
    double goal_tolerance_ = 0.25;

    double getYawFromQuaternion(const geometry_msgs::msg::Quaternion& q) const;
    double normalizeAngle(double angle) const;
};

}

#endif