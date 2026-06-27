#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_
 
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
 
#include "costmap_core.hpp"
 
class CostmapNode : public rclcpp::Node {
  public:
    CostmapNode();
    
    // Place callback function here
    void subscribeMessage(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  
  private:
    // This is where we make a CostmapCore object
    robot::CostmapCore costmap_;

    // Place these constructs here
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr og_msg_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr ld_sub;
};
 
#endif 