#ifndef CONTROL_NODE_HPP_
#define CONTROL_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "control_core.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/pose.hpp"

class ControlNode : public rclcpp::Node {
  public:
    ControlNode();

    void pathCallback(nav_msgs::msg::Path::SharedPtr msg);
    void odomCallback(nav_msgs::msg::Odometry::SharedPtr msg);
    void timerCallback();

  private:
    robot::ControlCore control_;
    size_t target_index_ = 0;
    
    // Path
    nav_msgs::msg::Path latest_path_;
    bool path_recieved = false;

    // Path
    geometry_msgs::msg::Pose curr_pos_;
    bool odom_recieved = false;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr sub_path_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_o_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_twist_;

    rclcpp::TimerBase::SharedPtr timer_;

};

#endif
