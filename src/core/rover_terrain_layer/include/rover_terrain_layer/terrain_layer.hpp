// Nav2 costmap layer that costs terrain from FastDEM's slope / step / roughness
// feature layers. Replaces the obstacle/voxel layer's role for terrain costing.
#ifndef ROVER_TERRAIN_LAYER__TERRAIN_LAYER_HPP_
#define ROVER_TERRAIN_LAYER__TERRAIN_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "grid_map_msgs/msg/grid_map.hpp"
#include "grid_map_core/grid_map_core.hpp"

#include "rover_terrain_layer/terrain_cost.hpp"

namespace rover_terrain_layer
{

class TerrainLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TerrainLayer() = default;
  ~TerrainLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override;
  void activate() override;
  void deactivate() override;
  bool isClearable() override {return true;}

private:
  void gridMapCallback(const grid_map_msgs::msg::GridMap::ConstSharedPtr msg);
  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & parameters);

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  std::mutex map_mutex_;
  grid_map::GridMap grid_;
  bool has_grid_{false};
  std::string grid_frame_;

  // Bounds of the most recent grid, in the costmap's global frame.
  double last_min_x_{0.0}, last_min_y_{0.0}, last_max_x_{0.0}, last_max_y_{0.0};
  bool bounds_valid_{false};

  TerrainThresholds thresholds_;
  std::string grid_topic_;
  std::string slope_layer_, step_layer_, roughness_layer_;
  bool mark_unknown_as_lethal_{false};
  // Radial margin beyond the footprint that is force-cleared each cycle; see
  // the comment on the parameter in terrain_layer.cpp.
  double footprint_clear_margin_{0.30};
  // Not provided by CostmapLayer in Jazzy; tracked here.
  bool rolling_window_{false};
  int combination_method_{1};   // 1 = max, matching nav2's convention
};

}  // namespace rover_terrain_layer

#endif  // ROVER_TERRAIN_LAYER__TERRAIN_LAYER_HPP_
