#ifndef COSTMAP_CORE_HPP_
#define COSTMAP_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot
{

class CostmapCore {
  public:
    nav_msgs::msg::OccupancyGrid buildCostmap(
      const sensor_msgs::msg::LaserScan::SharedPtr msg, 
      int width, 
      int height, 
      double resolution
    );

    void InflateGrid(nav_msgs::msg::OccupancyGrid &grid);
};

}
#endif  