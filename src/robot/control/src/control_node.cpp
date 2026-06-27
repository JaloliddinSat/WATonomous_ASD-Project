#include "control_node.hpp"

#include <chrono>
#include <functional>
#include <memory>

ControlNode::ControlNode(): Node("control"), control_(robot::ControlCore(this->get_logger())) {
  sub_path_ = this->create_subscription<nav_msgs::msg::Path>(
       "/path", 10,
       std::bind(&ControlNode::pathCallback, this, std::placeholders::_1)
  );

  sub_o_ = this->create_subscription<nav_msgs::msg::Odometry>(
       "/odom/filtered", 10,
       std::bind(&ControlNode::odomCallback, this, std::placeholders::_1)
  );

  pub_twist_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&ControlNode::timerCallback, this)
  );
}

void ControlNode::pathCallback(nav_msgs::msg::Path::SharedPtr msg) {
  latest_path_ = *msg;
  path_recieved = true;
  
  if (target_index_ >= latest_path_.poses.size()) {
    target_index_ = 0;
  }
}

void ControlNode::odomCallback(nav_msgs::msg::Odometry::SharedPtr msg) {
  curr_pos_ = msg->pose.pose;  
  odom_recieved = true;
}


void ControlNode::timerCallback() {
  if (!path_recieved || !odom_recieved) {
    return;
  }

  geometry_msgs::msg::Twist cmd = control_.computeCommand(
    curr_pos_,
    latest_path_,
    target_index_
  );

  pub_twist_->publish(cmd);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
