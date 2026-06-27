#include "costmap_core.hpp"

namespace robot
{
    
nav_msgs::msg::OccupancyGrid CostmapCore::buildCostmap(
    const sensor_msgs::msg::LaserScan::SharedPtr msg, 
    int width, 
    int height, 
    double resolution
) {
    nav_msgs::msg::OccupancyGrid grid;

    grid.info.origin.position.x = -(width * resolution) / 2.0;
    grid.info.origin.position.y = -(height * resolution) / 2.0; 
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    grid.info.width = width;
    grid.info.height = height;

    // Resizing + Resolution
    grid.data.resize(width * height, 0);
    grid.info.resolution = resolution;

    // Initialize to 0
    for (int x = 0; x < width; ++x) {
        for (int y = 0; y < height; ++y) {
        int idx = y * width + x;
        grid.data[idx] = 0; 
        }
    }

    // Take in Range data and add it to the occupancy map.
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      float range = msg->ranges[i];

      if (!std::isfinite(range)) {
        continue;
      }

      if (range < msg->range_min || range > msg->range_max) {
        continue;
      }

      float angle = msg->angle_min + i * msg->angle_increment;

      int x = static_cast<int>((range * std::cos(angle)) / resolution + width / 2);
      int y = static_cast<int>((range * std::sin(angle)) / resolution + height / 2);

      if (x < 0 || x >= width || y < 0 || y >= height) {
        continue;
      }

      int idx = y * width + x;
      grid.data[idx] = 100;
    }
    return grid;
}

void CostmapCore::InflateGrid(nav_msgs::msg::OccupancyGrid &grid) {
  int inflate_val = 15;
  int max_cost = 100;

  int width = grid.info.width;
  int height = grid.info.height;

  float inflation_val_meters = inflate_val * grid.info.resolution;

  auto original_data = grid.data;

  // This is to locate where there is an obstactle
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {

        int idx = y * width + x;

        if (original_data[idx] != max_cost) {
          continue;
        } 

        // Obstactle found, now indexes points around it
        // (50, 50)
        for (int inf_y = -inflate_val; inf_y <= inflate_val; ++inf_y) {
          for (int inf_x = -inflate_val; inf_x <= inflate_val; ++inf_x) {
            
            // Index
            int x_pos = x + inf_x;
            int y_pos = y + inf_y;

            // Check if it's outside grid
            if (x_pos < 0 || x_pos >= width || y_pos < 0 || y_pos >= height) {
              continue;
            } 
            int inf_idx = y_pos * width + x_pos;

            // Distance
            float distance = (sqrt(inf_x * inf_x + inf_y * inf_y)) * grid.info.resolution;
            if (distance > inflation_val_meters) {
              continue;
            }

            // Calculating Cost: 
            float cost = max_cost * (1 - (distance / inflation_val_meters));

            // Check if cost not already above calculated cost, then apply cost
            if (grid.data[inf_idx] > cost) {
              continue;
            }
            grid.data[inf_idx] = cost;
          }
        }
    }
  }
}

}

