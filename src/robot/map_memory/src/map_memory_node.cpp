#include <chrono>
#include <memory>

#include "map_memory_node.hpp"

using namespace std::chrono_literals;

MapMemoryNode::MapMemoryNode()
: Node("map_memory"),
  map_memory_(robot::MapMemoryCore(this->get_logger()))
{
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap",
    10,
    std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1)
  );

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered",
    10,
    std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1)
  );

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/map",
    10
  );

  timer_ = this->create_wall_timer(
    500ms,
    std::bind(&MapMemoryNode::timerCallback, this)
  );

  RCLCPP_INFO(this->get_logger(), "Map memory node started.");
}

void MapMemoryNode::costmapCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_costmap_ = msg;
}

void MapMemoryNode::odomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_odom_ = msg;
}

void MapMemoryNode::timerCallback()
{
  if (!latest_costmap_ || !latest_odom_) {
    return;
  }

  auto map = map_memory_.updateMap(*latest_costmap_, *latest_odom_);
  map_pub_->publish(map);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}