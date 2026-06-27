#include "map_memory_node.hpp"
#include <cmath>

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger())) {
    // Initalize global_map
    global_map_.info.width = 300;
    global_map_.info.height = 300;  
    global_map_.info.resolution = 0.1;

    global_map_.info.origin.position.x = -15.0;
    global_map_.info.origin.position.y = -15.0;
    global_map_.info.origin.position.z = 0.0;
    global_map_.info.origin.orientation.w = 1.0;

    global_map_.data.resize(300 * 300, 0);
    global_map_.header.frame_id = "sim_world";

    // Construct the Subscribers
    sub_og = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 10,
      std::bind(&MapMemoryNode::occupancy_sub, this, std::placeholders::_1)
    );

    sub_o = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10,
      std::bind(&MapMemoryNode::odom_sub, this, std::placeholders::_1)
    );

    // Construct the Publisher + Timer
    pub_og = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(250),
      std::bind(&MapMemoryNode::map_pub, this)
    );
}

void MapMemoryNode::occupancy_sub(const nav_msgs::msg::OccupancyGrid::SharedPtr map_msg) {
  updated_map = *map_msg;
  recieved = true;
}

void MapMemoryNode::odom_sub(const nav_msgs::msg::Odometry::SharedPtr odom_msg) {
  latest_pose_ = odom_msg->pose.pose;
  odom_received = true;
}

void MapMemoryNode::map_pub() {
  if (recieved && odom_received) {
    map_memory_.update_global(global_map_, updated_map, latest_pose_);
  }

  global_map_.header.stamp = this->now();
  global_map_.header.frame_id = "sim_world";

  pub_og->publish(global_map_);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
