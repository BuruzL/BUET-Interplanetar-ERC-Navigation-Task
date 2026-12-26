// gridmap_to_costmap_node.cpp
//
// Subscribes to a grid_map_msgs/GridMap (e.g. from FastDEM), derives a
// slope-based traversability layer from its elevation layer, and converts
// that into a nav_msgs/OccupancyGrid via GridMapRosConverter::toOccupancyGrid.
//
// Publish this OccupancyGrid on a topic and point a *second instance* of
// nav2_costmap_2d::StaticLayer at it in your global costmap -- this
// deliberately reuses a stock, already-proven Nav2 plugin rather than
// writing a new costmap layer plugin from scratch.
//
// Uses GridMapRosConverter::fromMessage() for deserialization rather than
// hand-parsing the message -- grid_map's internal storage is a circular
// buffer for efficient repositioning, and the converter handles that
// correctly; reimplementing that by hand risks a silently-scrambled grid.

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "grid_map_msgs/msg/grid_map.hpp"
#include "grid_map_ros/grid_map_ros.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

using std::placeholders::_1;

class GridMapToCostmapNode : public rclcpp::Node
{
public:
  GridMapToCostmapNode()
  : Node("gridmap_to_costmap_node")
  {
    gridmap_topic_ = this->declare_parameter<std::string>(
      "gridmap_topic", "/fastdem/postprocess/gridmap");
    costmap_topic_ = this->declare_parameter<std::string>(
      "costmap_topic", "/gridmap_costmap/costmap");
    elevation_layer_ = this->declare_parameter<std::string>(
      "elevation_layer", "elevation");
    max_slope_deg_ = this->declare_parameter<double>("max_slope_deg", 30.0);
    // Compare against neighbours this many cells away instead of the immediate
    // 4-neighbours. The height step scales with the baseline while elevation
    // NOISE does not, so a wider stencil raises the signal-to-noise of the
    // slope test without changing which real slopes it rejects.
    neighbor_distance_ = this->declare_parameter<int>("neighbor_distance", 3);
    // Cells whose elevation variance exceeds this are treated as UNKNOWN
    // rather than judged. With FastDEM's max_variance of 0.01 m^2 a barely
    // observed cell has sigma = 0.1 m, the same size as the step threshold,
    // so noise alone was marking such cells lethal.
    max_variance_ = this->declare_parameter<double>("max_variance", 0.0025);
    // How many of the 4 neighbours must exceed the step threshold before the
    // cell is called lethal. 1 reproduces the old any-neighbour behaviour.
    min_violating_neighbors_ = this->declare_parameter<int>("min_violating_neighbors", 2);
    variance_layer_ = this->declare_parameter<std::string>("variance_layer", "variance");
    unknown_as_obstacle_ = this->declare_parameter<bool>("unknown_as_obstacle", false);

    // Transient-local + reliable so this behaves like a "map" publisher --
    // matches what nav2_costmap_2d::StaticLayer expects by default.
    auto pub_qos = rclcpp::QoS(1).transient_local().reliable();
    costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(costmap_topic_, pub_qos);

    // Use reliable QoS for the subscriber to match typical GridMap publishers.
    // SensorDataQoS() is best_effort/volatile and may drop messages or miss latched maps.
    auto sub_qos = rclcpp::QoS(5).reliable();
    gridmap_sub_ = this->create_subscription<grid_map_msgs::msg::GridMap>(
      gridmap_topic_, sub_qos,
      std::bind(&GridMapToCostmapNode::gridMapCallback, this, _1));

    RCLCPP_INFO(get_logger(),
      "gridmap_to_costmap_node: %s -> %s (elevation layer '%s', max_slope=%.1f deg)",
      gridmap_topic_.c_str(), costmap_topic_.c_str(),
      elevation_layer_.c_str(), max_slope_deg_);
  }

private:
  void gridMapCallback(const grid_map_msgs::msg::GridMap::ConstSharedPtr msg)
  {
    grid_map::GridMap map;
    if (!grid_map::GridMapRosConverter::fromMessage(*msg, map)) {
      RCLCPP_WARN(get_logger(), "Failed to convert incoming GridMap message");
      return;
    }

    if (!map.exists(elevation_layer_)) {
      RCLCPP_WARN(get_logger(),
        "GridMap has no '%s' layer (check 'elevation_layer' param against "
        "FastDEM's actual layer name); %zu layers present: [%s]",
        elevation_layer_.c_str(), map.getLayers().size(),
        [this, &map]() {
          std::string s;
          for (const auto & l : map.getLayers()) { s += l + " "; }
          return s;
        }().c_str());
      return;
    }

    computeTraversabilityLayer(map);

    nav_msgs::msg::OccupancyGrid occupancy_grid;
    // 0.0 -> free (occupancy 0), 1.0 -> lethal (occupancy 100).
    // Cells left NaN in the traversability layer convert to unknown (-1),
    // per grid_map's own convention in toOccupancyGrid.
    grid_map::GridMapRosConverter::toOccupancyGrid(
      map, "traversability", 0.0f, 1.0f, occupancy_grid);

    occupancy_grid.header.stamp = this->now();
    costmap_pub_->publish(occupancy_grid);
  }

  void computeTraversabilityLayer(grid_map::GridMap & map)
  {
    // FIX: Use float NaN since GridMap stores layers as Eigen::MatrixXf.
    map.add("traversability", std::numeric_limits<float>::quiet_NaN());

    const double max_slope_rad = max_slope_deg_ * M_PI / 180.0;
    const double resolution = map.getResolution();
    const int d = std::max(1, neighbor_distance_);
    // Baseline is d cells, so the admissible height change scales with d.
    const double max_height_step = std::tan(max_slope_rad) * resolution * d;

    const std::vector<std::pair<int, int>> neighbor_offsets = {
      {d, 0}, {-d, 0}, {0, d}, {0, -d}
    };

    const bool use_variance = map.exists(variance_layer_);
    if (!use_variance) {
      RCLCPP_WARN_ONCE(get_logger(),
        "GridMap has no '%s' layer; skipping the variance gate. Poorly observed "
        "cells may be marked lethal by noise.", variance_layer_.c_str());
    }

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index index(*it);

      if (!map.isValid(index, elevation_layer_)) {
        continue;  // stays NaN -> unknown
      }
      // Too uncertain to judge: leave it unknown so the planner may still
      // route through it (allow_unknown), rather than declaring it lethal.
      if (use_variance && map.isValid(index, variance_layer_) &&
          map.at(variance_layer_, index) > static_cast<float>(max_variance_)) {
        continue;
      }
      const float center = map.at(elevation_layer_, index);

      int violating = 0;
      int checked = 0;
      bool has_neighbor = false;

      for (const auto & offset : neighbor_offsets) {
        const grid_map::Index neighbor_index(index(0) + offset.first, index(1) + offset.second);
        if (!map.isValid(neighbor_index, elevation_layer_)) {
          continue;
        }
        has_neighbor = true;
        ++checked;
        const float neighbor = map.at(elevation_layer_, neighbor_index);

        if (std::fabs(center - neighbor) > static_cast<float>(max_height_step)) {
          ++violating;
        }
      }

      // Require agreement among neighbours rather than condemning a cell on a
      // single one. A lone noisy neighbour used to be enough to mark a cell
      // lethal, which is why flat, driveable ground came out as obstacle: with
      // 4 independent neighbours, a per-neighbour false-positive rate p gives
      // a per-cell rate of ~4p at a threshold of 1, but only ~6p^2 at 2.
      // A real slope or step trips several neighbours at once, so genuine
      // obstacles still register.
      const bool obstacle =
          has_neighbor && violating >= std::min(min_violating_neighbors_, checked);

      if (!has_neighbor) {
        // No valid neighbors to check continuity against -- fall back to
        // the conservative/permissive choice per unknown_as_obstacle_.
        map.at("traversability", index) = unknown_as_obstacle_ ? 1.0f : 0.0f;
        continue;
      }

      map.at("traversability", index) = obstacle ? 1.0f : 0.0f;
    }
  }

  std::string gridmap_topic_;
  std::string costmap_topic_;
  std::string elevation_layer_;
  double max_slope_deg_;
  int neighbor_distance_;
  int min_violating_neighbors_;
  double max_variance_;
  std::string variance_layer_;
  bool unknown_as_obstacle_;

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr gridmap_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GridMapToCostmapNode>());
  rclcpp::shutdown();
  return 0;
}