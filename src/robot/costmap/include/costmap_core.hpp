#ifndef COSTMAP_CORE_HPP_
#define COSTMAP_CORE_HPP_

#include <cmath>
#include <cstdint>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

class CostmapCore {
  public:
    explicit CostmapCore(const rclcpp::Logger& logger);

    nav_msgs::msg::OccupancyGrid generateCostmap(
      const sensor_msgs::msg::LaserScan& scan);

  private:
    rclcpp::Logger logger_;

    double resolution_ = 0.1;   // meters per grid cell
    int width_ = 200;           // 200 cells = 20 meters
    int height_ = 200;
    double origin_x_ = -10.0;   // robot/lidar is roughly at center
    double origin_y_ = -10.0;

    void markObstacle(
      nav_msgs::msg::OccupancyGrid& grid,
      int gx,
      int gy,
      int inflation_radius);
};

}  

#endif