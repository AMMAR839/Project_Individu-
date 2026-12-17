#include <cstddef>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ev_costmap_layers
{

class StaticPreservingObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {
      return;
    }

    const auto * observed = getCharMap();
    auto * combined = master.getCharMap();
    const auto width = master.getSizeInCellsX();
    for (int row = min_j; row < max_j; ++row) {
      auto index = static_cast<std::size_t>(row) * width + min_i;
      for (int col = min_i; col < max_i; ++col, ++index) {
        if (combined[index] != nav2_costmap_2d::NO_INFORMATION &&
          observed[index] == nav2_costmap_2d::LETHAL_OBSTACLE)
        {
          combined[index] = nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      }
    }
  }
};

}  // namespace ev_costmap_layers

PLUGINLIB_EXPORT_CLASS(
  ev_costmap_layers::StaticPreservingObstacleLayer, nav2_costmap_2d::Layer)
