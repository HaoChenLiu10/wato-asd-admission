#ifndef MAP_MEMORY_CORE_HPP_
#define MAP_MEMORY_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace robot
{

class MapMemoryCore {
  public:
    explicit MapMemoryCore(const rclcpp::Logger& logger);

    nav_msgs::msg::OccupancyGrid updateMap(
      const nav_msgs::msg::OccupancyGrid& local_costmap,
      const nav_msgs::msg::Odometry& odom);

    nav_msgs::msg::OccupancyGrid getMap() const;

  private:
    rclcpp::Logger logger_;

    nav_msgs::msg::OccupancyGrid global_map_;

    double resolution_ = 0.1;
    int width_ = 400;
    int height_ = 400;
    double origin_x_ = -20.0;
    double origin_y_ = -20.0;

    bool initialized_ = false;

    void initializeMap();
};

}

#endif