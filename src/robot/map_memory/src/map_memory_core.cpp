#include "map_memory_core.hpp"
#include <cmath>

namespace robot
{

MapMemoryCore::MapMemoryCore(const rclcpp::Logger& logger) 
  : logger_(logger) {}

void MapMemoryCore::update_global(
  nav_msgs::msg::OccupancyGrid& global_map,
  const nav_msgs::msg::OccupancyGrid& local_map,
  const geometry_msgs::msg::Pose& robot_pose
) {
  double robot_x = robot_pose.position.x;
  double robot_y = robot_pose.position.y;

  const auto& q = robot_pose.orientation;

  double yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
  );

  double cos_yaw = std::cos(yaw);
  double sin_yaw = std::sin(yaw);

  int local_width = local_map.info.width;
  int local_height = local_map.info.height;

  int global_width = global_map.info.width;
  int global_height = global_map.info.height;

  double local_res = local_map.info.resolution;
  double global_res = global_map.info.resolution;

  auto localToGlobalIndex = [&](int x, int y, int& global_idx) -> bool {
    double local_x = local_map.info.origin.position.x + (x + 0.5) * local_res;
    double local_y = local_map.info.origin.position.y + (y + 0.5) * local_res;

    double world_x = robot_x + cos_yaw * local_x - sin_yaw * local_y;
    double world_y = robot_y + sin_yaw * local_x + cos_yaw * local_y;

    int global_x = (world_x - global_map.info.origin.position.x) / global_res;
    int global_y = (world_y - global_map.info.origin.position.y) / global_res;

    if (global_x < 0 || global_x >= global_width ||
        global_y < 0 || global_y >= global_height) {
      return false;
    }

    global_idx = global_y * global_width + global_x;
    return true;
  };

  // First clear the area currently seen by the robot
  for (int y = 0; y < local_height; ++y) {
    for (int x = 0; x < local_width; ++x) {
      int global_idx;

      if (localToGlobalIndex(x, y, global_idx)) {
        global_map.data[global_idx] = 0;
      }
    }
  }

  // Then add current obstacles/inflation
  for (int y = 0; y < local_height; ++y) {
    for (int x = 0; x < local_width; ++x) {
      int local_idx = y * local_width + x;
      int8_t cost = local_map.data[local_idx];

      if (cost <= 0) {
        continue;
      }

      int global_idx;

      if (localToGlobalIndex(x, y, global_idx)) {
        if (global_map.data[global_idx] < cost) {
          global_map.data[global_idx] = cost;
        }
      }
    }
  }
}

} 
