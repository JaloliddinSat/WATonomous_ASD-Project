#ifndef MAP_MEMORY_NODE_HPP_
#define MAP_MEMORY_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include <chrono>
#include <functional>
#include <memory>

#include "map_memory_core.hpp"

class MapMemoryNode : public rclcpp::Node {
  public:
    MapMemoryNode();

    void occupancy_sub(const nav_msgs::msg::OccupancyGrid::SharedPtr map_msg);

    void odom_sub(const nav_msgs::msg::Odometry::SharedPtr odom_msg);

    void map_pub();

  private:
    double init_x = 0;
    double init_y = 0;
    bool should_update = true;
    bool recieved = false;
    nav_msgs::msg::OccupancyGrid updated_map;
    nav_msgs::msg::OccupancyGrid global_map_;
    geometry_msgs::msg::Pose latest_pose_;
    bool odom_received = false;

    robot::MapMemoryCore map_memory_;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_og;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_o;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_og;

    rclcpp::TimerBase::SharedPtr timer_;
};

#endif 
