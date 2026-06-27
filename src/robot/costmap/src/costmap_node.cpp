#include <chrono>
#include <memory>
#include <cmath>
 
#include "costmap_node.hpp"
 
// Constuctor
CostmapNode::CostmapNode() : Node("costmap") {

  this->declare_parameter<int>("grid_width", 300);
  this->declare_parameter<int>("grid_height", 300);
  this->declare_parameter<double>("resolution", 0.1);


  og_msg_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

  ld_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar", 10,
    std::bind(&CostmapNode::subscribeMessage, this, std::placeholders::_1)
  );
}
 
// Subscribing -> Creating a grid and filling it with obstactles -> Inflating
void CostmapNode::subscribeMessage(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
  int width = this->get_parameter("grid_width").as_int();
  int height = this->get_parameter("grid_height").as_int();
  double resolution = this->get_parameter("resolution").as_double();

  auto grid = costmap_.buildCostmap(msg, width, height, resolution);
  grid.header.stamp = this->now();
  grid.header.frame_id = msg->header.frame_id;

  // Add inflation to obstacles in grid
  costmap_.InflateGrid(grid);

  // Publish
  og_msg_->publish(grid);
}

// Main
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}