#ifndef PLANNER_CORE_HPP_
#define PLANNER_CORE_HPP_

#include <cmath>
#include <cstdint>
#include <queue>
#include <vector>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace robot
{

class PlannerCore {
  public:
    explicit PlannerCore(const rclcpp::Logger& logger);

    nav_msgs::msg::Path planPath(
      const nav_msgs::msg::OccupancyGrid& map,
      const nav_msgs::msg::Odometry& odom,
      const geometry_msgs::msg::PointStamped& goal);

  private:
    rclcpp::Logger logger_;

    bool worldToGrid(
      const nav_msgs::msg::OccupancyGrid& map,
      double wx,
      double wy,
      int& gx,
      int& gy) const;

    geometry_msgs::msg::PoseStamped gridToPose(
      const nav_msgs::msg::OccupancyGrid& map,
      int gx,
      int gy) const;

    bool isInside(
      const nav_msgs::msg::OccupancyGrid& map,
      int gx,
      int gy) const;

    bool isOccupied(
      const nav_msgs::msg::OccupancyGrid& map,
      int gx,
      int gy) const;

    int toIndex(
      const nav_msgs::msg::OccupancyGrid& map,
      int gx,
      int gy) const;
};

}  

#endif