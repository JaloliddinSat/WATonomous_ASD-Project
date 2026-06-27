#ifndef PLANNER_CORE_HPP_
#define PLANNER_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"

namespace robot
{

class PlannerCore {
  public:
    explicit PlannerCore(const rclcpp::Logger& logger);

    nav_msgs::msg::Path planPath(
      nav_msgs::msg::OccupancyGrid current_map_, 
      geometry_msgs::msg::Pose current_pos_, 
      geometry_msgs::msg::PointStamped goal_
    );
    
    double distance(
      geometry_msgs::msg::Pose current_pos_, 
      geometry_msgs::msg::PointStamped goal_
    );

  private:
    rclcpp::Logger logger_;
};

}  

#endif  
