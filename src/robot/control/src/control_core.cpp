#include "control_core.hpp"
#include <cmath>

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger) 
  : logger_(logger) {}

geometry_msgs::msg::Twist ControlCore::computeCommand(
  const geometry_msgs::msg::Pose& current_pose,
  const nav_msgs::msg::Path& path,
  size_t& target_index
) {
  geometry_msgs::msg::Twist cmd;

  // No path = stop
  if (path.poses.empty()) {
    return cmd;
  }

  // Finished path = stop
  if (target_index >= path.poses.size()) {
    return cmd;
  }
  double robot_x = current_pose.position.x;
  double robot_y = current_pose.position.y;
  double target_x = path.poses[target_index].pose.position.x;
  double target_y = path.poses[target_index].pose.position.y;
  
  // Difference in distance + distance
  double dx = target_x - robot_x;
  double dy = target_y - robot_y;
  double distance = std::sqrt(dx * dx + dy * dy);

  // If close to this waypoint, move to next waypoint
  if (distance < 0.25) {
    target_index++;

    if (target_index >= path.poses.size()) {
      return cmd;
    }

    // Recalculate everything
    target_x = path.poses[target_index].pose.position.x;
    target_y = path.poses[target_index].pose.position.y;
    dx = target_x - robot_x;
    dy = target_y - robot_y;
    distance = std::sqrt(dx * dx + dy * dy);
  }

  // Angle towards target & robot's current rotational angle (yaw)
  double target_angle = std::atan2(dy, dx);
  const auto& q = current_pose.orientation;
  double yaw = std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z)
  );
  // Difference between where we want to see and where the robot currently sees
  // Normalize these between 180 and -180 degrees
  double angle_error = target_angle - yaw;
  while (angle_error > M_PI) {
    angle_error -= 2.0 * M_PI;
  }
  while (angle_error < -M_PI) {
    angle_error += 2.0 * M_PI;
  }


  // ========== Commands ==========
  // Turn toward target
  cmd.angular.z = 1.5 * angle_error;

  if (cmd.angular.z > 1.0) {
    cmd.angular.z = 1.0;
  }

  if (cmd.angular.z < -1.0) {
    cmd.angular.z = -1.0;
  }

  // If facing wrong direction, rotate first
  if (std::abs(angle_error) > 0.4) {
    cmd.linear.x = 0.0;
  } else if (std::abs(angle_error) > 0.2) {
    cmd.linear.x = 0.5;
  } else {
    cmd.linear.x = 0.9;
  }

  return cmd;
}

}  
