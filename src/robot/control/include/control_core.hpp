#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include <cstddef>

namespace robot
{

class ControlCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    ControlCore(const rclcpp::Logger& logger);

    geometry_msgs::msg::Twist computeCommand(
      const geometry_msgs::msg::Pose& current_pose,
      const nav_msgs::msg::Path& path,
      size_t& target_index
    );
  
  private:
    rclcpp::Logger logger_;
};

} 

#endif 
