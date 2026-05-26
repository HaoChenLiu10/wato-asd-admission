#include "planner_core.hpp"

namespace robot
{

PlannerCore::PlannerCore(const rclcpp::Logger& logger)
: logger_(logger) {}

nav_msgs::msg::Path PlannerCore::planPath(
  const nav_msgs::msg::OccupancyGrid& map,
  const nav_msgs::msg::Odometry& odom,
  const geometry_msgs::msg::PointStamped& goal)
{
  nav_msgs::msg::Path path;
  path.header.stamp = odom.header.stamp;
  path.header.frame_id = map.header.frame_id.empty() ? "sim_world" : map.header.frame_id;

  int start_x = 0;
  int start_y = 0;
  int goal_x = 0;
  int goal_y = 0;

  const double robot_x = odom.pose.pose.position.x;
  const double robot_y = odom.pose.pose.position.y;

  if (!worldToGrid(map, robot_x, robot_y, start_x, start_y)) {
    RCLCPP_WARN(logger_, "Robot position is outside the map.");
    return path;
  }

  if (!worldToGrid(map, goal.point.x, goal.point.y, goal_x, goal_y)) {
    RCLCPP_WARN(logger_, "Goal point is outside the map.");
    return path;
  }

  if (isOccupied(map, start_x, start_y)) {
    RCLCPP_WARN(logger_, "Start cell is occupied.");
    return path;
  }

  if (isOccupied(map, goal_x, goal_y)) {
    RCLCPP_WARN(logger_, "Goal cell is occupied.");
    return path;
  }

  const int width = static_cast<int>(map.info.width);
  const int height = static_cast<int>(map.info.height);
  const int total_cells = width * height;

  std::vector<int> parent(total_cells, -1);
  std::vector<bool> visited(total_cells, false);
  std::queue<int> q;

  const int start_index = toIndex(map, start_x, start_y);
  const int goal_index = toIndex(map, goal_x, goal_y);

  q.push(start_index);
  visited[start_index] = true;
  parent[start_index] = start_index;

  const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  bool found = false;

  while (!q.empty()) {
    const int current = q.front();
    q.pop();

    if (current == goal_index) {
      found = true;
      break;
    }

    const int cx = current % width;
    const int cy = current / width;

    for (int i = 0; i < 8; ++i) {
      const int nx = cx + dx[i];
      const int ny = cy + dy[i];

      if (!isInside(map, nx, ny)) {
        continue;
      }

      if (isOccupied(map, nx, ny)) {
        continue;
      }

      const int next_index = toIndex(map, nx, ny);

      if (visited[next_index]) {
        continue;
      }

      visited[next_index] = true;
      parent[next_index] = current;
      q.push(next_index);
    }
  }

  if (!found) {
    RCLCPP_WARN(logger_, "No path found.");
    return path;
  }

  std::vector<int> reversed_indices;
  int current = goal_index;

  while (current != start_index) {
    reversed_indices.push_back(current);
    current = parent[current];

    if (current < 0) {
      RCLCPP_WARN(logger_, "Path reconstruction failed.");
      return nav_msgs::msg::Path();
    }
  }

  reversed_indices.push_back(start_index);
  std::reverse(reversed_indices.begin(), reversed_indices.end());

  // Downsample path so control node does not receive too many points.
  const int step = 5;

  for (size_t i = 0; i < reversed_indices.size(); i += step) {
    const int index = reversed_indices[i];
    const int gx = index % width;
    const int gy = index / width;

    path.poses.push_back(gridToPose(map, gx, gy));
  }

  // Ensure final goal is included.
  if (!reversed_indices.empty()) {
    const int index = reversed_indices.back();
    const int gx = index % width;
    const int gy = index / width;
    path.poses.push_back(gridToPose(map, gx, gy));
  }

  RCLCPP_INFO(logger_, "Generated path with %zu poses.", path.poses.size());

  return path;
}

bool PlannerCore::worldToGrid(
  const nav_msgs::msg::OccupancyGrid& map,
  double wx,
  double wy,
  int& gx,
  int& gy) const
{
  const double origin_x = map.info.origin.position.x;
  const double origin_y = map.info.origin.position.y;
  const double resolution = map.info.resolution;

  gx = static_cast<int>((wx - origin_x) / resolution);
  gy = static_cast<int>((wy - origin_y) / resolution);

  return isInside(map, gx, gy);
}

geometry_msgs::msg::PoseStamped PlannerCore::gridToPose(
  const nav_msgs::msg::OccupancyGrid& map,
  int gx,
  int gy) const
{
  geometry_msgs::msg::PoseStamped pose;

  pose.header.frame_id = map.header.frame_id.empty() ? "sim_world" : map.header.frame_id;
  pose.header.stamp = rclcpp::Clock().now();

  pose.pose.position.x =
    map.info.origin.position.x + (static_cast<double>(gx) + 0.5) * map.info.resolution;
  pose.pose.position.y =
    map.info.origin.position.y + (static_cast<double>(gy) + 0.5) * map.info.resolution;
  pose.pose.position.z = 0.0;

  pose.pose.orientation.w = 1.0;

  return pose;
}

bool PlannerCore::isInside(
  const nav_msgs::msg::OccupancyGrid& map,
  int gx,
  int gy) const
{
  return gx >= 0 &&
         gy >= 0 &&
         gx < static_cast<int>(map.info.width) &&
         gy < static_cast<int>(map.info.height);
}

bool PlannerCore::isOccupied(
  const nav_msgs::msg::OccupancyGrid& map,
  int gx,
  int gy) const
{
  if (!isInside(map, gx, gy)) {
    return true;
  }

  const int index = toIndex(map, gx, gy);
  const int8_t value = map.data[index];

  // Treat only inflated/occupied cells as blocked.
  // Unknown cells (-1) are treated as traversable for MVP.
  return value >= 50;
}

int PlannerCore::toIndex(
  const nav_msgs::msg::OccupancyGrid& map,
  int gx,
  int gy) const
{
  return gy * static_cast<int>(map.info.width) + gx;
}

}