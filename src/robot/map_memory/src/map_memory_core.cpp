#include "map_memory_core.hpp"

namespace robot
{

MapMemoryCore::MapMemoryCore(const rclcpp::Logger& logger)
: logger_(logger)
{
  initializeMap();
}

void MapMemoryCore::initializeMap()
{
  global_map_.header.frame_id = "sim_world";

  global_map_.info.resolution = resolution_;
  global_map_.info.width = width_;
  global_map_.info.height = height_;

  global_map_.info.origin.position.x = origin_x_;
  global_map_.info.origin.position.y = origin_y_;
  global_map_.info.origin.position.z = 0.0;
  global_map_.info.origin.orientation.w = 1.0;

  // -1 = unknown, 0 = free, 100 = occupied
  global_map_.data.assign(width_ * height_, -1);

  initialized_ = true;
}

nav_msgs::msg::OccupancyGrid MapMemoryCore::updateMap(
  const nav_msgs::msg::OccupancyGrid& local_costmap,
  const nav_msgs::msg::Odometry& odom)
{
  if (!initialized_) {
    initializeMap();
  }

  global_map_.header.stamp = odom.header.stamp;

  const double robot_x = odom.pose.pose.position.x;
  const double robot_y = odom.pose.pose.position.y;

  const double local_origin_x = local_costmap.info.origin.position.x;
  const double local_origin_y = local_costmap.info.origin.position.y;
  const double local_resolution = local_costmap.info.resolution;

  for (unsigned int ly = 0; ly < local_costmap.info.height; ++ly) {
    for (unsigned int lx = 0; lx < local_costmap.info.width; ++lx) {
      const int local_index = ly * local_costmap.info.width + lx;
      const int8_t value = local_costmap.data[local_index];

      // Ignore unknown/free cells for the first MVP.
      // We only store obstacles/inflated obstacles.
      if (value < 50) {
        continue;
      }

      const double local_x = local_origin_x + static_cast<double>(lx) * local_resolution;
      const double local_y = local_origin_y + static_cast<double>(ly) * local_resolution;

      // Simplified transform: local costmap frame + robot position.
      // This ignores robot yaw for now.
      const double world_x = robot_x + local_x;
      const double world_y = robot_y + local_y;

      const int gx = static_cast<int>((world_x - origin_x_) / resolution_);
      const int gy = static_cast<int>((world_y - origin_y_) / resolution_);

      if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) {
        continue;
      }

      const int global_index = gy * width_ + gx;
      global_map_.data[global_index] =
        std::max<int8_t>(global_map_.data[global_index], value);
    }
  }

  return global_map_;
}

nav_msgs::msg::OccupancyGrid MapMemoryCore::getMap() const
{
  return global_map_;
}

}