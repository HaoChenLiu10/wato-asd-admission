#include "costmap_core.hpp"

namespace robot
{

CostmapCore::CostmapCore(const rclcpp::Logger& logger) : logger_(logger) {}

nav_msgs::msg::OccupancyGrid CostmapCore::generateCostmap(
  const sensor_msgs::msg::LaserScan& scan)
{
  nav_msgs::msg::OccupancyGrid grid;

  grid.header.stamp = scan.header.stamp;

  // The costmap is local to the lidar/robot frame.
  // If this causes visualization issues later, try "robot/chassis/lidar".
  grid.header.frame_id = scan.header.frame_id.empty()
    ? "robot/chassis/lidar"
    : scan.header.frame_id;

  grid.info.resolution = resolution_;
  grid.info.width = width_;
  grid.info.height = height_;

  grid.info.origin.position.x = origin_x_;
  grid.info.origin.position.y = origin_y_;
  grid.info.origin.position.z = 0.0;
  grid.info.origin.orientation.w = 1.0;

  // 0 = free, 100 = occupied
  grid.data.assign(width_ * height_, 0);

  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const float range = scan.ranges[i];

    if (!std::isfinite(range)) {
      continue;
    }

    if (range < scan.range_min || range > scan.range_max) {
      continue;
    }

    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;

    const double x = static_cast<double>(range) * std::cos(angle);
    const double y = static_cast<double>(range) * std::sin(angle);

    const int gx = static_cast<int>((x - origin_x_) / resolution_);
    const int gy = static_cast<int>((y - origin_y_) / resolution_);

    markObstacle(grid, gx, gy, 2);
  }

  return grid;
}

void CostmapCore::markObstacle(
  nav_msgs::msg::OccupancyGrid& grid,
  int gx,
  int gy,
  int inflation_radius)
{
  for (int dx = -inflation_radius; dx <= inflation_radius; ++dx) {
    for (int dy = -inflation_radius; dy <= inflation_radius; ++dy) {
      const int x = gx + dx;
      const int y = gy + dy;

      if (x < 0 || x >= width_ || y < 0 || y >= height_) {
        continue;
      }

      const int index = y * width_ + x;

      if (dx == 0 && dy == 0) {
        grid.data[index] = 100;
      } else {
        grid.data[index] = std::max<int8_t>(grid.data[index], 50);
      }
    }
  }
}

}