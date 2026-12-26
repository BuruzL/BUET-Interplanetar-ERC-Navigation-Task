// Pins the behaviour the design depends on: a small sharp rock must be lethal
// while a gently rising hill stays driveable, even though the hill has far more
// cumulative elevation change.
#include <gtest/gtest.h>
#include "rover_terrain_layer/terrain_cost.hpp"

using namespace rover_terrain_layer;

namespace
{
TerrainThresholds roverLimits()
{
  TerrainThresholds t;
  t.max_slope_deg = 30.0;     // rover climb limit
  t.max_step_height = 0.15;   // wheel/clearance limit
  t.max_roughness = 0.05;     // std-dev about the local plane
  t.cost_ramp_start = 0.5;
  t.analysis_radius = 0.35;   // matches FastDEM feature_extraction
  return t;
}
}  // namespace

// A gentle hill: consistently sloped, but locally smooth. Cumulative elevation
// over the hill is large; what matters is that per-cell step and roughness stay
// small and the slope is inside the rover's limit.
TEST(TerrainCost, GentleHillIsDriveable)
{
  const auto t = roverLimits();
  const uint8_t cost = terrainCost(/*slope*/ 12.0, /*step*/ 0.02, /*rough*/ 0.008, t);
  EXPECT_EQ(cost, kFreeSpace) << "a 12 deg smooth hill must not be costed";
  EXPECT_NE(cost, kLethalObstacle);
}

// The same hill climbed to just under the limit: still driveable, but it should
// now carry cost so the planner prefers a flatter route when one exists.
TEST(TerrainCost, SteepeningHillGetsGraduatedCostNotLethal)
{
  const auto t = roverLimits();
  const uint8_t mid = terrainCost(22.5, 0.02, 0.008, t);   // 75% of limit
  const uint8_t near = terrainCost(28.0, 0.02, 0.008, t);  // 93% of limit

  EXPECT_GT(mid, kFreeSpace) << "past the ramp start it must cost something";
  EXPECT_LT(mid, kLethalObstacle);
  EXPECT_GT(near, mid) << "cost must increase as the limit is approached";
  EXPECT_LT(near, kLethalObstacle) << "still climbable, so not lethal";
}

// A small sharp rock: concentrated step and roughness. This is the case a plain
// elevation threshold cannot separate from a hill.
TEST(TerrainCost, SharpRockIsLethal)
{
  const auto t = roverLimits();
  // 0.25 m rock: step and roughness both blow past their limits.
  EXPECT_EQ(terrainCost(35.0, 0.25, 0.09, t), kLethalObstacle);
}

// The discriminator: a rock that is NOT especially steep in the PCA fit still
// has to be rejected on step height alone.
TEST(TerrainCost, RockRejectedOnStepEvenWhenSlopeLooksMild)
{
  const auto t = roverLimits();
  const uint8_t rock = terrainCost(/*slope*/ 10.0, /*step*/ 0.30, /*rough*/ 0.01, t);
  EXPECT_EQ(rock, kLethalObstacle)
    << "step height alone must be able to condemn a cell";
}

// ... and the converse: a steep-but-smooth slope must not be condemned by the
// step/roughness terms.
TEST(TerrainCost, SteepSmoothSlopeNotCondemnedByStepOrRoughness)
{
  const auto t = roverLimits();
  const uint8_t s = terrainCost(29.0, 0.03, 0.01, t);
  EXPECT_LT(s, kLethalObstacle);
}

// Side-by-side: this is the property the whole layer exists to provide.
TEST(TerrainCost, RockOutranksHillDirectly)
{
  const auto t = roverLimits();
  const uint8_t hill = terrainCost(20.0, 0.04, 0.012, t);
  const uint8_t rock = terrainCost(20.0, 0.22, 0.075, t);
  EXPECT_LT(hill, rock);
  EXPECT_EQ(rock, kLethalObstacle);
  EXPECT_NE(hill, kLethalObstacle);
}

TEST(TerrainCost, ExceedingAnySingleLimitIsLethal)
{
  const auto t = roverLimits();
  EXPECT_EQ(terrainCost(31.0, 0.01, 0.01, t), kLethalObstacle);   // slope

  // Step is judged AFTER removing the slope-explained part. At 5 deg over a
  // 0.7 m window, 0.061 m of any measured range is incline, so the raw value
  // has to clear limit + 0.061 to be a genuine step. (A raw 0.16 here is NOT
  // lethal, and should not be: 0.099 m of real step is inside the limit.)
  const double slope_part = 2.0 * t.analysis_radius * std::tan(5.0 * M_PI / 180.0);
  EXPECT_EQ(terrainCost(5.0, slope_part + 0.16, 0.01, t), kLethalObstacle);
  EXPECT_NE(terrainCost(5.0, 0.16, 0.01, t), kLethalObstacle);

  EXPECT_EQ(terrainCost(5.0, 0.01, 0.051, t), kLethalObstacle);   // roughness
}

TEST(TerrainCost, UnknownEverywhereIsNoInformation)
{
  const auto t = roverLimits();
  const double nan = std::nan("");
  EXPECT_EQ(terrainCost(nan, nan, nan, t), kNoInformation);
}

// Partial data must still be costed on what is known, rather than discarded.
TEST(TerrainCost, PartiallyKnownCellIsStillCosted)
{
  const auto t = roverLimits();
  const double nan = std::nan("");
  EXPECT_EQ(terrainCost(nan, 0.40, nan, t), kLethalObstacle);
  EXPECT_EQ(terrainCost(nan, 0.01, nan, t), kFreeSpace);
}

TEST(TerrainCost, RampIsMonotonic)
{
  const auto t = roverLimits();
  uint8_t prev = 0;
  for (double s = 15.0; s <= 29.5; s += 0.5) {
    const uint8_t c = terrainCost(s, 0.0, 0.0, t);
    EXPECT_GE(c, prev) << "cost must never decrease as slope rises (at " << s << " deg)";
    EXPECT_LT(c, kLethalObstacle);
    prev = c;
  }
}

// ---------------------------------------------------------------------------
// Slope-corrected step. FastDEM's `step` is a height RANGE over the analysis
// window, so a smooth incline produces a large raw step. Measured on the live
// map: median slope 4.98 deg predicted 0.061 m and median measured step was
// 0.0606 m, so the raw signal was almost pure slope and condemned 20.1% of
// cells versus 5.9% for slope itself.

TEST(SlopeCorrectedStep, SmoothSlopeContributesNoResidualStep)
{
  const auto t = roverLimits();
  // 15 deg smooth ground: raw range over a 0.7 m window is 0.7*tan(15) = 0.188 m,
  // which alone would blow the 0.15 m limit.
  const double raw = 2.0 * t.analysis_radius * std::tan(15.0 * M_PI / 180.0);
  EXPECT_GT(raw, t.max_step_height) << "precondition: raw step exceeds the limit";
  EXPECT_NEAR(slopeCorrectedStep(raw, 15.0, t), 0.0, 1e-9);
  EXPECT_NE(terrainCost(15.0, raw, 0.01, t), kLethalObstacle)
    << "a smooth 15 deg hill must not be lethal";
}

TEST(SlopeCorrectedStep, RockOnTopOfSlopeStillDetected)
{
  const auto t = roverLimits();
  const double slope_part = 2.0 * t.analysis_radius * std::tan(10.0 * M_PI / 180.0);
  const double rock = 0.30;                     // genuine step on the incline
  EXPECT_NEAR(slopeCorrectedStep(slope_part + rock, 10.0, t), rock, 1e-9);
  EXPECT_EQ(terrainCost(10.0, slope_part + rock, 0.02, t), kLethalObstacle);
}

TEST(SlopeCorrectedStep, NeverNegative)
{
  const auto t = roverLimits();
  EXPECT_GE(slopeCorrectedStep(0.01, 25.0, t), 0.0);
}

TEST(SlopeCorrectedStep, UnknownSlopeLeavesStepUntouched)
{
  const auto t = roverLimits();
  const double nan = std::nan("");
  // Without a slope estimate we cannot attribute any of the range to incline,
  // so stay conservative and use the raw value.
  EXPECT_DOUBLE_EQ(slopeCorrectedStep(0.40, nan, t), 0.40);
  EXPECT_EQ(terrainCost(nan, 0.40, nan, t), kLethalObstacle);
}
