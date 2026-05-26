#include <chrono>
#include <memory>

#include "planner_node.hpp"

using namespace std::chrono_literals;

PlannerNode::PlannerNode()
: Node("planner"),
  planner_(robot::PlannerCore(this->get_logger()))
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map",
    10,
    std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1)
  );

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered",
    10,
    std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1)
  );

  goal_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point",
    10,
    std::bind(&PlannerNode::goalPointCallback, this, std::placeholders::_1)
  );

  clicked_point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point",
    10,
    std::bind(&PlannerNode::clickedPointCallback, this, std::placeholders::_1)
  );

  move_base_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/move_base_simple/goal",
    10,
    std::bind(&PlannerNode::moveBaseGoalCallback, this, std::placeholders::_1)
  );

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
    "/path",
    10
  );

  timer_ = this->create_wall_timer(
    1000ms,
    std::bind(&PlannerNode::timerCallback, this)
  );

  RCLCPP_INFO(this->get_logger(), "Planner node started.");
}

void PlannerNode::mapCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  latest_map_ = msg;
}

void PlannerNode::odomCallback(
  const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_odom_ = msg;
}

void PlannerNode::goalPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  latest_goal_ = msg;
  has_goal_ = true;

  RCLCPP_INFO(
    this->get_logger(),
    "Received /goal_point: x=%.2f, y=%.2f",
    msg->point.x,
    msg->point.y
  );
}

void PlannerNode::clickedPointCallback(
  const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  latest_goal_ = msg;
  has_goal_ = true;

  RCLCPP_INFO(
    this->get_logger(),
    "Received /clicked_point: x=%.2f, y=%.2f",
    msg->point.x,
    msg->point.y
  );
}

void PlannerNode::moveBaseGoalCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  auto goal = std::make_shared<geometry_msgs::msg::PointStamped>();
  goal->header = msg->header;
  goal->point.x = msg->pose.position.x;
  goal->point.y = msg->pose.position.y;
  goal->point.z = msg->pose.position.z;

  latest_goal_ = goal;
  has_goal_ = true;

  RCLCPP_INFO(
    this->get_logger(),
    "Received /move_base_simple/goal: x=%.2f, y=%.2f",
    goal->point.x,
    goal->point.y
  );
}

void PlannerNode::timerCallback()
{
  if (!latest_map_ || !latest_odom_ || !has_goal_ || !latest_goal_) {
    return;
  }

  auto path = planner_.planPath(*latest_map_, *latest_odom_, *latest_goal_);

  if (!path.poses.empty()) {
    path_pub_->publish(path);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}