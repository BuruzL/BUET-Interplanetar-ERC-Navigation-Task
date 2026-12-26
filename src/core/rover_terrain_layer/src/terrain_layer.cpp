#include "rover_terrain_layer/terrain_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "grid_map_ros/grid_map_ros.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"

namespace rover_terrain_layer
{

void TerrainLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"TerrainLayer: failed to lock node"};
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("grid_topic", rclcpp::ParameterValue(std::string("/fastdem/postprocess/gridmap")));
  declareParameter("slope_layer", rclcpp::ParameterValue(std::string("slope")));
  declareParameter("step_layer", rclcpp::ParameterValue(std::string("step")));
  declareParameter("roughness_layer", rclcpp::ParameterValue(std::string("roughness")));
  // Rover limits. Every one of these is runtime-tunable via the parameter
  // callback below -- nothing here is baked in at build time.
  declareParameter("max_slope_deg", rclcpp::ParameterValue(30.0));
  declareParameter("max_step_height", rclcpp::ParameterValue(0.15));
  declareParameter("max_roughness", rclcpp::ParameterValue(0.05));
  declareParameter("cost_ramp_start", rclcpp::ParameterValue(0.5));
  // Must match feature_extraction.analysis_radius in the FastDEM config: it is
  // how much of the measured step is explained by slope alone.
  declareParameter("analysis_radius", rclcpp::ParameterValue(0.35));
  declareParameter("mark_unknown_as_lethal", rclcpp::ParameterValue(false));
  // Radial margin, beyond the footprint, cleared around the robot. The
  // upstream self-filter deletes returns that land on the rover's body, which
  // leaves a data void under and just around it; cells on the rim of that void
  // see only partial data, so their step/roughness spikes and they come out
  // LETHAL. Inflation then spreads INSCRIBED_INFLATED across the robot's own
  // cell and SmacPlanner2D refuses to plan with "Start occupied" -- measured
  // with a lethal cell 0.246 m from centre against a 0.369 m inscribed radius (the CAD half-width
  // then; 0.412 m measured).
  // Clearing a margin removes the rim artifacts without hiding real obstacles,
  // which cannot be inside the robot anyway.
  declareParameter("footprint_clear_margin", rclcpp::ParameterValue(0.30));
  declareParameter("combination_method", rclcpp::ParameterValue(1));

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "grid_topic", grid_topic_);
  node->get_parameter(name_ + "." + "slope_layer", slope_layer_);
  node->get_parameter(name_ + "." + "step_layer", step_layer_);
  node->get_parameter(name_ + "." + "roughness_layer", roughness_layer_);
  node->get_parameter(name_ + "." + "max_slope_deg", thresholds_.max_slope_deg);
  node->get_parameter(name_ + "." + "max_step_height", thresholds_.max_step_height);
  node->get_parameter(name_ + "." + "max_roughness", thresholds_.max_roughness);
  node->get_parameter(name_ + "." + "cost_ramp_start", thresholds_.cost_ramp_start);
  node->get_parameter(name_ + "." + "analysis_radius", thresholds_.analysis_radius);
  node->get_parameter(name_ + "." + "mark_unknown_as_lethal", mark_unknown_as_lethal_);
  node->get_parameter(name_ + "." + "footprint_clear_margin", footprint_clear_margin_);
  node->get_parameter(name_ + "." + "combination_method", combination_method_);

  rolling_window_ = layered_costmap_->isRolling();
  matchSize();
  current_ = false;
  default_value_ = nav2_costmap_2d::NO_INFORMATION;
  resetMaps();

  // FastDEM publishes with default (reliable) QoS; a sensor-data profile here
  // would be silently incompatible and receive nothing.
  sub_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
    grid_topic_, rclcpp::QoS(1).reliable(),
    std::bind(&TerrainLayer::gridMapCallback, this, std::placeholders::_1));

  param_cb_ = node->add_on_set_parameters_callback(
    std::bind(&TerrainLayer::onParameterChange, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "TerrainLayer '%s': %s -> slope<=%.1f deg, step<=%.3f m, roughness<=%.3f m "
    "(ramp from %.0f%% of limit)",
    name_.c_str(), grid_topic_.c_str(), thresholds_.max_slope_deg,
    thresholds_.max_step_height, thresholds_.max_roughness,
    thresholds_.cost_ramp_start * 100.0);
}

rcl_interfaces::msg::SetParametersResult TerrainLayer::onParameterChange(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(map_mutex_);

  for (const auto & p : parameters) {
    const std::string & full = p.get_name();
    if (full == name_ + ".max_slope_deg") {
      thresholds_.max_slope_deg = p.as_double();
    } else if (full == name_ + ".max_step_height") {
      thresholds_.max_step_height = p.as_double();
    } else if (full == name_ + ".max_roughness") {
      thresholds_.max_roughness = p.as_double();
    } else if (full == name_ + ".cost_ramp_start") {
      const double v = p.as_double();
      if (v < 0.0 || v >= 1.0) {
        result.successful = false;
        result.reason = "cost_ramp_start must be in [0, 1)";
        return result;
      }
      thresholds_.cost_ramp_start = v;
    } else if (full == name_ + ".analysis_radius") {
      thresholds_.analysis_radius = p.as_double();
    } else if (full == name_ + ".mark_unknown_as_lethal") {
      mark_unknown_as_lethal_ = p.as_bool();
    } else if (full == name_ + ".enabled") {
      enabled_ = p.as_bool();
    } else {
      continue;
    }
    RCLCPP_INFO(logger_, "TerrainLayer '%s': %s updated at runtime",
      name_.c_str(), full.c_str());
  }
  return result;
}

void TerrainLayer::gridMapCallback(const grid_map_msgs::msg::GridMap::ConstSharedPtr msg)
{
  grid_map::GridMap incoming;
  if (!grid_map::GridMapRosConverter::fromMessage(*msg, incoming)) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "TerrainLayer: GridMap conversion failed");
    return;
  }
  std::lock_guard<std::mutex> lock(map_mutex_);
  grid_ = std::move(incoming);
  grid_frame_ = msg->header.frame_id;
  has_grid_ = true;
}

void TerrainLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  (void)robot_yaw;
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  if (!enabled_) {return;}

  std::lock_guard<std::mutex> lock(map_mutex_);
  if (!has_grid_) {return;}

  // Transform the grid into the costmap's global frame. In the intended setup
  // FastDEM runs LOCAL, publishing in odom, so this is usually identity -- but
  // a global costmap in the map frame needs the ScanContext correction applied,
  // and doing it here keeps the layer correct in both cases.
  const std::string & target = layered_costmap_->getGlobalFrameID();
  double tx = 0.0, ty = 0.0, tyaw = 0.0;
  if (!grid_frame_.empty() && grid_frame_ != target) {
    try {
      auto tf = tf_->lookupTransform(target, grid_frame_, tf2::TimePointZero);
      tx = tf.transform.translation.x;
      ty = tf.transform.translation.y;
      tyaw = tf2::getYaw(tf.transform.rotation);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "TerrainLayer: %s -> %s unavailable: %s",
        grid_frame_.c_str(), target.c_str(), ex.what());
      return;
    }
  }

  const bool have_slope = grid_.exists(slope_layer_);
  const bool have_step = grid_.exists(step_layer_);
  const bool have_rough = grid_.exists(roughness_layer_);
  if (!have_slope && !have_step && !have_rough) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "TerrainLayer: none of '%s'/'%s'/'%s' present. Is FastDEM's "
      "feature_extraction enabled?",
      slope_layer_.c_str(), step_layer_.c_str(), roughness_layer_.c_str());
    return;
  }

  const double cs = std::cos(tyaw), sn = std::sin(tyaw);
  double lo_x = std::numeric_limits<double>::max();
  double lo_y = std::numeric_limits<double>::max();
  double hi_x = std::numeric_limits<double>::lowest();
  double hi_y = std::numeric_limits<double>::lowest();

  for (grid_map::GridMapIterator it(grid_); !it.isPastEnd(); ++it) {
    const grid_map::Index idx(*it);
    const double slope = have_slope ? grid_.at(slope_layer_, idx) : std::nan("");
    const double step = have_step ? grid_.at(step_layer_, idx) : std::nan("");
    const double rough = have_rough ? grid_.at(roughness_layer_, idx) : std::nan("");

    const uint8_t cost = terrainCost(slope, step, rough, thresholds_);
    if (cost == kNoInformation && !mark_unknown_as_lethal_) {continue;}
    const uint8_t applied =
      (cost == kNoInformation) ? kLethalObstacle : cost;

    grid_map::Position p;
    if (!grid_.getPosition(idx, p)) {continue;}
    const double wx = cs * p.x() - sn * p.y() + tx;
    const double wy = sn * p.x() + cs * p.y() + ty;

    unsigned int mx, my;
    if (!worldToMap(wx, wy, mx, my)) {continue;}
    setCost(mx, my, applied);

    lo_x = std::min(lo_x, wx); hi_x = std::max(hi_x, wx);
    lo_y = std::min(lo_y, wy); hi_y = std::max(hi_y, wy);
  }

  // Safety net: never let the robot's own footprint be lethal. A self-return
  // that slips past the upstream filter would otherwise surround the rover with
  // lethal cells and the planner would return no path at all -- observed as
  // "0 plans received" before the self-filter was added. Clearing the footprint
  // is standard practice for marking layers and costs nothing when it is empty.
  {
    const auto & fp = layered_costmap_->getFootprint();
    if (!fp.empty()) {
      // Push each vertex outward from the footprint centroid by the margin,
      // so the cleared region covers the rim of the self-filter's data void.
      double cx = 0.0, cy = 0.0;
      for (const auto & pt : fp) { cx += pt.x; cy += pt.y; }
      cx /= static_cast<double>(fp.size());
      cy /= static_cast<double>(fp.size());

      std::vector<geometry_msgs::msg::Point> grown;
      grown.reserve(fp.size());
      for (const auto & pt : fp) {
        const double dx = pt.x - cx, dy = pt.y - cy;
        const double r = std::hypot(dx, dy);
        geometry_msgs::msg::Point g = pt;
        if (r > 1e-6 && footprint_clear_margin_ > 0.0) {
          const double k = (r + footprint_clear_margin_) / r;
          g.x = cx + dx * k;
          g.y = cy + dy * k;
        }
        grown.push_back(g);
        lo_x = std::min(lo_x, g.x); hi_x = std::max(hi_x, g.x);
        lo_y = std::min(lo_y, g.y); hi_y = std::max(hi_y, g.y);
      }
      setConvexPolygonCost(grown, nav2_costmap_2d::FREE_SPACE);
    }
  }

  if (lo_x <= hi_x) {
    // Include the previous footprint so cells that are no longer covered get
    // cleared rather than leaving stale obstacles behind.
    if (bounds_valid_) {
      *min_x = std::min(*min_x, last_min_x_); *max_x = std::max(*max_x, last_max_x_);
      *min_y = std::min(*min_y, last_min_y_); *max_y = std::max(*max_y, last_max_y_);
    }
    last_min_x_ = lo_x; last_max_x_ = hi_x;
    last_min_y_ = lo_y; last_max_y_ = hi_y;
    bounds_valid_ = true;

    *min_x = std::min(*min_x, lo_x); *max_x = std::max(*max_x, hi_x);
    *min_y = std::min(*min_y, lo_y); *max_y = std::max(*max_y, hi_y);
    current_ = true;
  }
}

void TerrainLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {return;}
  switch (combination_method_) {
    case 0:
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 2:
      updateWithTrueOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 1:
    default:
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
      break;
  }
}

void TerrainLayer::reset()
{
  std::lock_guard<std::mutex> lock(map_mutex_);
  resetMaps();
  has_grid_ = false;
  bounds_valid_ = false;
  current_ = false;
}

void TerrainLayer::activate() {}
void TerrainLayer::deactivate() {}

}  // namespace rover_terrain_layer

PLUGINLIB_EXPORT_CLASS(rover_terrain_layer::TerrainLayer, nav2_costmap_2d::Layer)
