#include "planner_core.hpp"
#include <vector>
#include <limits>
#include <queue>
#include <functional>
#include <algorithm>

namespace robot
{

PlannerCore::PlannerCore(const rclcpp::Logger& logger) 
: logger_(logger) {}

// A* algorithim
nav_msgs::msg::Path PlannerCore::planPath(
  nav_msgs::msg::OccupancyGrid current_map_, 
  geometry_msgs::msg::Pose current_pos_, 
  geometry_msgs::msg::PointStamped goal_
) {

  nav_msgs::msg::Path path;

  // ======Converting Positions to Grid======
  // Robot Position:
  int robot_x = (current_pos_.position.x - current_map_.info.origin.position.x) / current_map_.info.resolution;
  int robot_y = (current_pos_.position.y - current_map_.info.origin.position.y) / current_map_.info.resolution;
  if (robot_x < 0 || robot_x >= current_map_.info.width ||
      robot_y < 0 || robot_y >= current_map_.info.height) {
    return path;
  }
  int idx_robot = robot_y * current_map_.info.width + robot_x; 

  // Goal Position:
  int goal_x = (goal_.point.x - current_map_.info.origin.position.x) / current_map_.info.resolution;
  int goal_y = (goal_.point.y - current_map_.info.origin.position.y) / current_map_.info.resolution;
  if (goal_x < 0 || goal_x >= current_map_.info.width ||
      goal_y < 0 || goal_y >= current_map_.info.height) {
    return path;
  }
  int idx_goal = goal_y * current_map_.info.width + goal_x;
  // ========================================



  // =============A* Algorithm===============
  int width = current_map_.info.width;
  int height = current_map_.info.height;
  int total_cells = width * height;

  std::vector<double> g_score(total_cells, std::numeric_limits<double>::infinity());
  std::vector<int> parent(total_cells, -1);
  std::vector<bool> visited(total_cells, false);

  //Queue
  std::priority_queue<
    std::pair<double, int>,
    std::vector<std::pair<double, int>>,
    std::greater<std::pair<double, int>>
  > open_set;

  auto heuristic = [&](int idx) {
    int x = idx % width;
    int y = idx / width;

    int dx = goal_x - x;
    int dy = goal_y - y;

    return std::sqrt(dx * dx + dy * dy);
  };

  g_score[idx_robot] = 0.0;
  open_set.push({heuristic(idx_robot), idx_robot});

  while (!open_set.empty()) {
    int current = open_set.top().second;
    open_set.pop();

    if (visited[current]) {
      continue;
    }

    visited[current] = true;

    if (current == idx_goal) {
      break;
    }

    // The neighbours of the searched cell
    int dx[4] = {1, -1, 0, 0};
    int dy[4] = {0, 0, 1, -1};

    // Convert back to grid data
    int current_x = current % width;
    int current_y = current / width;

    // It4reate through array data
    for (int i = 0; i < 4; ++i) {
      int next_x = current_x + dx[i];
      int next_y = current_y + dy[i];

      if (next_x < 0 || next_x >= width || next_y < 0 || next_y >= height) {
        continue;
      }

      // If obstacle -> skip
      int next_idx = next_y * width + next_x;
      if (current_map_.data[next_idx] >= 100) {
        continue;
      }

      double obstacle_penalty = current_map_.data[next_idx] / 10.0;
      double new_g = g_score[current] + 1.0 + obstacle_penalty;

      if (new_g < g_score[next_idx]) {
        g_score[next_idx] = new_g;
        parent[next_idx] = current;

        // Sum up G-score and H_score to find the total score
        double f_score = new_g + heuristic(next_idx);
        open_set.push({f_score, next_idx});
      }
    }
  }

  if (parent[idx_goal] == -1 && idx_goal != idx_robot) {
    return path;
  }

  std::vector<int> path_cells;

  // going in reverse to find the robot's origin
  int current = idx_goal;
  while (current != -1) {
    // rebulding it
    path_cells.push_back(current);

    if (current == idx_robot) {
      break;
    }
    current = parent[current];
  }

  //flip path
  std::reverse(path_cells.begin(), path_cells.end());

  path.header.frame_id = "sim_world";
  for (int cell_idx : path_cells) {
    int cell_x = cell_idx % width;
    int cell_y = cell_idx / width;

    double world_x = current_map_.info.origin.position.x +
                    (cell_x + 0.5) * current_map_.info.resolution;

    double world_y = current_map_.info.origin.position.y +
                    (cell_y + 0.5) * current_map_.info.resolution;


    // Sending off
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "sim_world";

    pose.pose.position.x = world_x;
    pose.pose.position.y = world_y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;

    path.poses.push_back(pose);
  }

  return path;
  // ========================================

}
 
double PlannerCore::distance(
  geometry_msgs::msg::Pose current_pos_, 
  geometry_msgs::msg::PointStamped goal_
) {
  // Robot's Position
  float curr_x = current_pos_.position.x;
  float curr_y = current_pos_.position.y;

  // Goal's Position
  float goal_x = goal_.point.x;
  float goal_y = goal_.point.y;

  double distance = std::sqrt((goal_x - curr_x) * (goal_x - curr_x) +
                              (goal_y - curr_y) * (goal_y - curr_y));

  return distance;
}

} 
