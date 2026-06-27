#ifndef MAP_MEMORY_CORE_HPP_
#define MAP_MEMORY_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace robot
{

class MapMemoryCore {
  public:
    explicit MapMemoryCore(const rclcpp::Logger& logger);

    void update_global(
      nav_msgs::msg::OccupancyGrid& global_map,
      const nav_msgs::msg::OccupancyGrid& local_map,
      const geometry_msgs::msg::Pose& robot_pose
    );

  private:
    rclcpp::Logger logger_;
};

}  

#endif  
