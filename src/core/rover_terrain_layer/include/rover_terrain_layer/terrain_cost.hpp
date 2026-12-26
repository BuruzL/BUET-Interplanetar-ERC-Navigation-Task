// Pure cost model for terrain traversability. Kept free of ROS and of any
// costmap state so it can be unit tested directly -- see test/test_terrain_cost.cpp,
// which pins the rock-versus-hill behaviour.
#ifndef ROVER_TERRAIN_LAYER__TERRAIN_COST_HPP_
#define ROVER_TERRAIN_LAYER__TERRAIN_COST_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rover_terrain_layer
{

// Mirrors nav2_costmap_2d's values without pulling in the header, so this
// stays unit-testable in isolation.
static constexpr uint8_t kNoInformation = 255;
static constexpr uint8_t kLethalObstacle = 254;
static constexpr uint8_t kInscribedInflated = 253;
static constexpr uint8_t kFreeSpace = 0;

struct TerrainThresholds
{
  // Rover limits. Anything at or beyond a limit is lethal.
  double max_slope_deg{30.0};      // [deg]   from FastDEM's PCA plane normal
  double max_step_height{0.15};    // [m]     robust height range in the window
  double max_roughness{0.05};      // [m]     std-dev about the fitted plane

  // Radius of FastDEM's feature_extraction analysis window [m]. Used to
  // subtract the slope-explained part of the step measurement; must match
  // feature_extraction.analysis_radius in the FastDEM config.
  double analysis_radius{0.35};

  // Fraction of a limit at which graduated cost starts. Below this a cell is
  // free; between here and the limit cost ramps up, so the planner prefers
  // flatter ground before it is forced to.
  double cost_ramp_start{0.5};

  // Cost assigned at the top of the ramp, just below lethal. Using
  // INSCRIBED_INFLATED means the planner treats it as effectively blocking for
  // the footprint while still preferring it over true lethal.
  uint8_t max_graduated_cost{kInscribedInflated - 1};
};

// Maps one feature to a cost. NaN -> no information.
inline uint8_t featureCost(double value, double limit, const TerrainThresholds & t)
{
  if (std::isnan(value)) {return kNoInformation;}
  if (limit <= 0.0) {return kFreeSpace;}
  const double ratio = value / limit;
  if (ratio >= 1.0) {return kLethalObstacle;}
  if (ratio <= t.cost_ramp_start) {return kFreeSpace;}
  const double span = 1.0 - t.cost_ramp_start;
  if (span <= 0.0) {return kFreeSpace;}
  const double frac = (ratio - t.cost_ramp_start) / span;   // 0..1
  return static_cast<uint8_t>(std::lround(frac * t.max_graduated_cost));
}

// FastDEM's `step` is the p95-p05 height RANGE inside the analysis window, so a
// perfectly smooth incline still produces a large value: a window of diameter
// 2R on ground of slope theta spans 2R*tan(theta) in height. Measured on the
// live map, median slope 4.98 deg predicts 0.061 m and the median measured step
// was 0.0606 m -- i.e. the raw step signal is almost entirely slope, and
// thresholding it directly condemns gentle hills (20.1% of cells versus 5.9%
// for slope). Subtracting the slope-explained part leaves the height change the
// local plane does NOT account for, which is the actual step/obstacle signal
// and is what separates a rock from a hill.
inline double slopeCorrectedStep(
  double step_m, double slope_deg, const TerrainThresholds & t)
{
  if (std::isnan(step_m)) {return step_m;}
  if (std::isnan(slope_deg)) {return step_m;}   // no slope known: stay conservative
  const double expected = 2.0 * t.analysis_radius *
    std::tan(slope_deg * M_PI / 180.0);
  return std::max(0.0, step_m - std::max(0.0, expected));
}

// Combines slope, step and roughness. A cell is lethal if ANY feature exceeds
// its limit; otherwise it takes the worst graduated cost. Returns
// kNoInformation only when every feature is unknown, so a cell with partial
// data is still costed on what is known.
inline uint8_t terrainCost(
  double slope_deg, double step_m, double roughness_m, const TerrainThresholds & t)
{
  const uint8_t cs = featureCost(slope_deg, t.max_slope_deg, t);
  const uint8_t ct = featureCost(
    slopeCorrectedStep(step_m, slope_deg, t), t.max_step_height, t);
  const uint8_t cr = featureCost(roughness_m, t.max_roughness, t);

  bool any_known = false;
  uint8_t worst = kFreeSpace;
  for (uint8_t c : {cs, ct, cr}) {
    if (c == kNoInformation) {continue;}
    any_known = true;
    if (c == kLethalObstacle) {return kLethalObstacle;}
    worst = std::max(worst, c);
  }
  return any_known ? worst : kNoInformation;
}

}  // namespace rover_terrain_layer

#endif  // ROVER_TERRAIN_LAYER__TERRAIN_COST_HPP_
