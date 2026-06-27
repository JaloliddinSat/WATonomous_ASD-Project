#include "planner_node.hpp"

PlannerNode::PlannerNode() : Node("planner"), planner_(robot::PlannerCore(this->get_logger())) {
  sub_og_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
       "/map", 10,
       std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1)
  );

  sub_o_ = this->create_subscription<nav_msgs::msg::Odometry>(
       "/odom/filtered", 10,
       std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1)
  );

  sub_ps_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
       "/goal_point", 10,
       std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1)
  );

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&PlannerNode::timerCallback, this)
  );
}

void PlannerNode::mapCallback(nav_msgs::msg::OccupancyGrid::SharedPtr og_msg) {
  current_map_ = *og_msg;
  map_received = true;
}

void PlannerNode::odomCallback(nav_msgs::msg::Odometry::SharedPtr o_msg) {
  current_pos_ = o_msg->pose.pose;
  odom_received = true;
}

void PlannerNode::goalCallback(geometry_msgs::msg::PointStamped::SharedPtr ps_msg) {
  goal_ = *ps_msg;
  goal_received = true;
  goal_reached = false;
}

void PlannerNode::timerCallback() {
  // Check if all data is received
  if (!map_received || !odom_received || !goal_received) {
    return;
  }

  // Calculate distance
  double distance = planner_.distance(current_pos_, goal_);

  if (distance < 0.5) {
    goal_reached = true;
  }

  // If goal not reached, call planner
  if (!goal_reached) {
    
    // A* Implementation 
    nav_msgs::msg::Path path = planner_.planPath(current_map_, current_pos_, goal_);

    path.header.stamp = this->now();
    path.header.frame_id = "sim_world";

    pub_path_->publish(path);
  }
}



int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
