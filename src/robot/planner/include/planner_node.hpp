#ifndef PLANNER_NODE_HPP_
#define PLANNER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "planner_core.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"

class PlannerNode : public rclcpp::Node {
  public:
    PlannerNode();

    void mapCallback(nav_msgs::msg::OccupancyGrid::SharedPtr og_msg);
    void odomCallback(nav_msgs::msg::Odometry::SharedPtr o_msg);
    void goalCallback(geometry_msgs::msg::PointStamped::SharedPtr ps_msg);
    void timerCallback();

  private:
    robot::PlannerCore planner_;
    bool goal_reached = false;

    // mapCallback
    nav_msgs::msg::OccupancyGrid current_map_;
    bool map_received = false;

    // odomCallback
    geometry_msgs::msg::Pose current_pos_;
    bool odom_received = false;

    //goalCallback
    geometry_msgs::msg::PointStamped goal_;
    bool goal_received = false;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_og_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_ps_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_o_;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;

    rclcpp::TimerBase::SharedPtr timer_;

};

#endif 
