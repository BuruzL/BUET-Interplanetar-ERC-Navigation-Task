// Pins the kinematics against the geometry it claims to implement. These are
// the same invariants the original Python prototype checked, so a regression
// here is a real change in behaviour, not a change in style.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "rover_control/swerve_kinematics.hpp"
#include "rover_control/urdf_geometry.hpp"

using namespace rover_control;  // NOLINT

namespace
{
const double kWheelbase = 0.60, kTrack = 0.50;
Geometry geom() {return rectangle(kWheelbase, kTrack, 0.11);}

/// The real rover as the URDF describes it: measured track, wheelbase and
/// tread radius, axles asymmetric about the base origin, steering axes
/// directly above the wheel centres.
Geometry rover()
{
  Geometry g;
  g.pivot = {{{{0.37305, 0.352075}}, {{0.37305, -0.352075}},
    {{-0.52017, 0.352075}}, {{-0.52017, -0.352075}}}};
  g.wheel_radius_m = 0.1125;
  return g;
}

/// The same rover with each wheel 8.5 mm outboard of its steering axis, to
/// keep the offset terms of the kinematics under test.
Geometry roverWithOffset()
{
  Geometry g = rover();
  for (auto & p : g.pivot) {p[1] -= std::copysign(0.0085, p[1]);}
  g.wheel_offset_m = {{0.0085, -0.0085, 0.0085, -0.0085}};
  return g;
}
constexpr double kTol = 1e-6;
double deg(double r) {return r * 180.0 / M_PI;}
double rad(double d) {return d * M_PI / 180.0;}
}  // namespace

TEST(Swerve, StraightAheadIsZeroAngleEqualSpeed)
{
  auto t = swerve(geom(), 1.0, 0.0, 0.0, Targets{});
  for (const auto & m : t) {
    EXPECT_NEAR(m.angle_rad, 0.0, kTol);
    EXPECT_NEAR(m.speed_ms, 1.0, kTol);
  }
}

TEST(Swerve, StrafeLeftPutsEveryModuleAtNinetyDegrees)
{
  auto t = swerve(geom(), 0.0, 1.0, 0.0, Targets{});
  for (const auto & m : t) {
    EXPECT_NEAR(std::abs(deg(m.angle_rad)), 90.0, 1e-4);
  }
}

TEST(Swerve, NeverExceedsTheSteeringLimit)
{
  const auto g = geom();
  double worst = 0.0;
  for (double vx : {-1.0, 0.0, 1.0}) {
    for (double vy : {-1.0, 0.0, 1.0}) {
      for (double wz : {-1.5, 0.0, 1.5}) {
        for (const auto & m : swerve(g, vx, vy, wz, Targets{})) {
          worst = std::max(worst, std::abs(m.angle_rad));
        }
      }
    }
  }
  EXPECT_LE(worst, g.steer_limit_rad + 1e-9);
}

TEST(Swerve, ZeroCommandHoldsTheLastAngleAndZeroesSpeed)
{
  const auto g = geom();
  auto prev = swerve(g, 0.0, 1.0, 0.0, Targets{});
  auto held = swerve(g, 0.0, 0.0, 0.0, prev);
  for (size_t i = 0; i < kNumWheels; ++i) {
    EXPECT_NEAR(held[i].angle_rad, prev[i].angle_rad, kTol);
    EXPECT_DOUBLE_EQ(held[i].speed_ms, 0.0);
  }
}

TEST(Spot, WheelsAreTangentAndCounterRotate)
{
  const auto g = geom();
  auto t = spot(g, 1.0, Targets{});
  const double expect = deg(std::atan2(kWheelbase / 2, kTrack / 2));
  EXPECT_NEAR(std::abs(deg(t[FL].angle_rad)), expect, 0.5);
  EXPECT_LT(t[FL].speed_ms * t[FR].speed_ms, 0.0);   // left and right oppose
  EXPECT_NEAR(std::abs(t[FL].speed_ms), std::abs(t[BR].speed_ms), kTol);
}

TEST(Ackermann, RearWheelsStayStraightWithoutCounterSteer)
{
  auto t = ackermann(geom(), rad(25.0), 1.0, 0.0);
  EXPECT_NEAR(deg(t[BL].angle_rad), 0.0, 0.05);
  EXPECT_NEAR(deg(t[BR].angle_rad), 0.0, 0.05);
}

TEST(Ackermann, InnerWheelSteersMoreThanOuter)
{
  auto t = ackermann(geom(), rad(25.0), 1.0, 0.0);
  EXPECT_GT(t[FL].angle_rad, t[FR].angle_rad);
  EXPECT_GT(t[FR].angle_rad, 0.0);
  EXPECT_GT(std::abs(t[FR].speed_ms), std::abs(t[FL].speed_ms));  // outer runs faster
}

TEST(Ackermann, SatisfiesTheCotangentCondition)
{
  // The defining property: cot(inner) - cot(outer) == track / wheelbase.
  const auto g = geom();
  auto t = ackermann(g, rad(25.0), 1.0, 0.0);
  const double ci = 1.0 / std::tan(t[FL].angle_rad);
  const double co = 1.0 / std::tan(t[FR].angle_rad);
  EXPECT_NEAR(co - ci, kTrack / kWheelbase, 1e-9);
}

TEST(Ackermann, CounterSteerPutsRearOppositeFront)
{
  auto t = ackermann(geom(), rad(25.0), 1.0, -1.0);
  EXPECT_LT(t[BL].angle_rad, 0.0);
  EXPECT_GT(t[FL].angle_rad, 0.0);
}

TEST(Ackermann, SteersAtZeroSpeedButCommandsNoWheelSpeed)
{
  const auto g = geom();
  auto stopped = ackermann(g, rad(30.0), 0.0, 0.0);
  auto moving = ackermann(g, rad(30.0), 0.6, 0.0);
  for (size_t i = 0; i < kNumWheels; ++i) {
    EXPECT_NEAR(stopped[i].angle_rad, moving[i].angle_rad, kTol);  // aim first
    EXPECT_DOUBLE_EQ(stopped[i].speed_ms, 0.0);
  }
  EXPECT_GT(stopped[FL].angle_rad, rad(5.0));
}

TEST(Ackermann, ClampsToTheConfiguredMaximum)
{
  const auto g = geom();
  auto capped = ackermann(g, rad(89.0), 0.5, 0.0);
  auto at_cap = ackermann(g, g.ackermann_max_steer_rad, 0.5, 0.0);
  for (size_t i = 0; i < kNumWheels; ++i) {
    EXPECT_NEAR(capped[i].angle_rad, at_cap[i].angle_rad, kTol);
    // At the cap the rotation centre must still lie outside the track, or a
    // module would have to swing past -90 deg.
    EXPECT_LT(std::abs(at_cap[i].angle_rad), M_PI / 2);
  }
}

TEST(Crab, EveryModuleSameAngleAndSpeed)
{
  auto t = crab(geom(), rad(45.0), 0.8);
  for (const auto & m : t) {
    EXPECT_NEAR(deg(m.angle_rad), 45.0, kTol);
    EXPECT_NEAR(m.speed_ms, 0.8, kTol);
  }
}

TEST(Desaturate, ScalesDownKeepingTheShapeOfTheMotion)
{
  Targets t;
  t[FL].speed_ms = 4.0;
  t[FR].speed_ms = 2.0;
  t[BL].speed_ms = -1.0;
  t[BR].speed_ms = 0.0;
  auto d = desaturate(t, 1.0);
  EXPECT_NEAR(d[FL].speed_ms, 1.0, kTol);          // peak pinned to the limit
  EXPECT_NEAR(d[FR].speed_ms / d[FL].speed_ms, 0.5, kTol);   // ratios preserved
  EXPECT_NEAR(d[BL].speed_ms, -0.25, kTol);
}

TEST(Desaturate, LeavesAnAlreadyLegalCommandAlone)
{
  Targets t;
  t[FL].speed_ms = 0.5;
  auto d = desaturate(t, 1.0);
  EXPECT_NEAR(d[FL].speed_ms, 0.5, kTol);
}

TEST(Units, WheelSpeedRoundTrip)
{
  const auto g = geom();
  EXPECT_NEAR(radsToMs(g, msToRads(g, 0.73)), 0.73, 1e-9);
}

TEST(FromVector, FlipsRatherThanClampsWhenPointingBackwards)
{
  // A wheel asked to point 120 deg should come back as -60 deg with the speed
  // negated: the same physical motion, inside the limit.
  auto m = fromVector(std::cos(rad(120.0)), std::sin(rad(120.0)), M_PI / 2);
  EXPECT_NEAR(deg(m.angle_rad), -60.0, 1e-9);
  EXPECT_LT(m.speed_ms, 0.0);
}

// ---------------------------------------------------------------------------
// Asymmetric axles and wheel offset: the geometry the real rover has.
// ---------------------------------------------------------------------------

namespace
{
/// Contact point of module i for a given steering angle.
std::array<double, 2> contact(const Geometry & g, size_t i, double angle)
{
  const double d = g.wheel_offset_m[i];
  return {{g.pivot[i][0] - d * std::sin(angle), g.pivot[i][1] + d * std::cos(angle)}};
}
}  // namespace

TEST(Rover, SpotTurnRotatesAboutTheBaseOriginNotTheAxleMidpoint)
{
  // Every wheel heading must be perpendicular to the line from the ORIGIN to
  // its pivot. With the rectangle model the rotation centre sat at the axle
  // midpoint, 7.4 cm behind base_link, and this failed by ~4 deg.
  const auto g = rover();
  auto t = spot(g, 1.0, Targets{});
  for (size_t i = 0; i < kNumWheels; ++i) {
    const double hx = std::cos(t[i].angle_rad), hy = std::sin(t[i].angle_rad);
    EXPECT_NEAR(hx * g.pivot[i][0] + hy * g.pivot[i][1], 0.0, 1e-9) << "wheel " << i;
  }
}

TEST(Rover, SpotTurnWheelSpeedIsTheContactRadiusNotThePivotRadius)
{
  const auto g = roverWithOffset();
  const double wz = 0.8;
  auto t = spot(g, wz, Targets{});
  for (size_t i = 0; i < kNumWheels; ++i) {
    const auto c = contact(g, i, t[i].angle_rad);
    EXPECT_NEAR(std::abs(t[i].speed_ms), std::abs(wz) * std::hypot(c[0], c[1]), 1e-9)
      << "wheel " << i;
  }
}

TEST(Rover, EveryContactPointMovesAlongItsWheelInAnyMotion)
{
  // The defining no-slip condition, checked directly at the contact point:
  // its velocity has no sideways component and its forward component equals
  // the commanded wheel speed.
  for (const auto & g : {rover(), roverWithOffset()}) {
  for (double vx : {-0.7, 0.0, 0.4}) {
    for (double vy : {-0.3, 0.0, 0.5}) {
      for (double wz : {-1.1, 0.0, 0.6}) {
        if (vx == 0.0 && vy == 0.0 && wz == 0.0) {continue;}
        auto t = swerve(g, vx, vy, wz, Targets{});
        for (size_t i = 0; i < kNumWheels; ++i) {
          const auto c = contact(g, i, t[i].angle_rad);
          const double cvx = vx - wz * c[1], cvy = vy + wz * c[0];
          const double h[2] = {std::cos(t[i].angle_rad), std::sin(t[i].angle_rad)};
          EXPECT_NEAR(-cvx * h[1] + cvy * h[0], 0.0, 1e-9);
          EXPECT_NEAR(cvx * h[0] + cvy * h[1], t[i].speed_ms, 1e-9);
        }
      }
    }
  }
  }
}

TEST(Rover, AckermannRearWheelsStayStraightWithAsymmetricAxles)
{
  // The ICR must lie on the REAR axle line when only the front steers. The
  // old code placed the front axle at +L/2, which for this rover is 7.4 cm
  // off and put a small rear steer into every front-steer turn.
  auto t = ackermann(rover(), rad(25.0), 1.0, 0.0);
  EXPECT_NEAR(deg(t[BL].angle_rad), 0.0, 1e-9);
  EXPECT_NEAR(deg(t[BR].angle_rad), 0.0, 1e-9);
}

TEST(Rover, OdometryRecoversTheCommandedTwist)
{
  // Inverse then forward kinematics must round-trip exactly. The previous
  // odometry averaged the module vectors, which is only right for modules
  // centred on the origin: on this rover a pure spot turn read as ~0.07 m/s
  // of sideways drift.
  for (const auto & g : {rover(), roverWithOffset()}) {
  for (double vx : {-0.5, 0.0, 0.8}) {
    for (double vy : {-0.4, 0.0, 0.3}) {
      for (double wz : {-1.2, 0.0, 0.9}) {
        if (vx == 0.0 && vy == 0.0 && wz == 0.0) {continue;}
        auto t = swerve(g, vx, vy, wz, Targets{});
        PerWheel a{}, s{};
        for (size_t i = 0; i < kNumWheels; ++i) {a[i] = t[i].angle_rad; s[i] = t[i].speed_ms;}
        const auto tw = bodyTwist(g, a, s);
        EXPECT_NEAR(tw.vx, vx, 1e-9);
        EXPECT_NEAR(tw.vy, vy, 1e-9);
        EXPECT_NEAR(tw.wz, wz, 1e-9);
      }
    }
  }
  }
}

TEST(Rover, OdometryReadsZeroWhenTheWheelsAreStill)
{
  const auto g = rover();
  PerWheel a{{0.3, -0.2, 0.1, 0.0}}, s{};
  const auto tw = bodyTwist(g, a, s);
  EXPECT_NEAR(tw.vx, 0.0, 1e-12);
  EXPECT_NEAR(tw.vy, 0.0, 1e-12);
  EXPECT_NEAR(tw.wz, 0.0, 1e-12);
}

// ---------------------------------------------------------------------------
// Reading the geometry from a URDF.
// ---------------------------------------------------------------------------

namespace
{
// Same shape as the rover's: base_footprint -> base_link -> rocker -> steering
// mount (axis -z) -> wheel (axis -y on the left, +y on the right), with the
// wheel link frame at the centre and a cylinder collision.
std::string module(const std::string & w, double x, double side, double wy)
{
  const char * axis = side > 0 ? "0 -1 0" : "0 1 0";
  char buf[1400];
  std::snprintf(
    buf, sizeof(buf), R"(
  <link name="%s_mount_link"/>
  <joint name="%s_mount_joint" type="revolute">
    <origin xyz="%f %f -0.1"/><parent link="%s_rocker"/><child link="%s_mount_link"/>
    <axis xyz="0 0 -1"/><limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <link name="%s_wheel_link">
    <collision><origin xyz="0 0 0" rpy="1.5707963 0 0"/>
      <geometry><cylinder radius="0.1125" length="0.12"/></geometry></collision>
  </link>
  <joint name="%s_wheel_joint" type="continuous">
    <origin xyz="0 %f -0.13"/><parent link="%s_mount_link"/><child link="%s_wheel_link"/>
    <axis xyz="%s"/>
  </joint>)",
    w.c_str(), w.c_str(), x, side * 0.041575, side > 0 ? "left" : "right", w.c_str(),
    w.c_str(), w.c_str(), wy, w.c_str(), w.c_str(), axis);
  return buf;
}

std::string roverUrdf()
{
  std::string s = R"(<robot name="t">
  <link name="base_footprint"/><link name="base_link"/>
  <joint name="fp" type="fixed"><origin xyz="0 0 0.317"/>
    <parent link="base_footprint"/><child link="base_link"/></joint>
  <link name="left_rocker"/><link name="right_rocker"/>
  <joint name="ls" type="revolute"><origin xyz="-0.0735645 0.302 0.045"/>
    <parent link="base_link"/><child link="left_rocker"/><axis xyz="0 1 0"/>
    <limit lower="-0.26" upper="0.26" effort="1" velocity="1"/></joint>
  <joint name="rs" type="revolute"><origin xyz="-0.0735645 -0.302 0.045"/>
    <parent link="base_link"/><child link="right_rocker"/><axis xyz="0 1 0"/>
    <limit lower="-0.26" upper="0.26" effort="1" velocity="1"/></joint>)";
  s += module("FL", 0.445, +1, +0.0085);
  s += module("FR", 0.445, -1, -0.0085);
  s += module("BL", -0.445, +1, +0.0085);
  s += module("BR", -0.445, -1, -0.0085);
  return s + "\n</robot>";
}

const std::vector<std::string> kSteer{"FL_mount_joint", "FR_mount_joint", "BL_mount_joint",
  "BR_mount_joint"};
const std::vector<std::string> kDrive{"FL_wheel_joint", "FR_wheel_joint", "BL_wheel_joint",
  "BR_wheel_joint"};
}  // namespace

TEST(Urdf, ReadsPivotsOffsetsRadiusAndJointDirections)
{
  Geometry g;
  std::string report;
  ASSERT_TRUE(geometryFromUrdf(roverUrdf(), "base_footprint", kSteer, kDrive, 0.0, g, report))
    << report;
  EXPECT_NEAR(g.pivot[FL][0], 0.3714355, 1e-6);
  EXPECT_NEAR(g.pivot[BR][0], -0.5185645, 1e-6);
  EXPECT_NEAR(g.pivot[FL][1], 0.343575, 1e-6);
  EXPECT_NEAR(g.pivot[FR][1], -0.343575, 1e-6);
  EXPECT_NEAR(g.wheel_offset_m[FL], 0.0085, 1e-9);
  EXPECT_NEAR(g.wheel_offset_m[BR], -0.0085, 1e-9);
  // Wheel centres at +/-0.352075 m: the measured 704.15 mm track.
  EXPECT_NEAR(g.pivot[FL][1] + g.wheel_offset_m[FL], 0.352075, 1e-9);
  EXPECT_NEAR(g.wheel_radius_m, 0.1125, 1e-12);
  for (size_t i = 0; i < kNumWheels; ++i) {EXPECT_EQ(g.steer_sign[i], -1.0);}
  EXPECT_EQ(g.drive_sign[FL], -1.0);
  EXPECT_EQ(g.drive_sign[FR], +1.0);
  EXPECT_EQ(g.drive_sign[BL], -1.0);
  EXPECT_EQ(g.drive_sign[BR], +1.0);
}

TEST(Urdf, RadiusOverrideWins)
{
  Geometry g;
  std::string report;
  ASSERT_TRUE(geometryFromUrdf(roverUrdf(), "base_footprint", kSteer, kDrive, 0.110, g, report));
  EXPECT_NEAR(g.wheel_radius_m, 0.110, 1e-12);
}

TEST(Urdf, RejectsAMissingJointWithAUsefulMessage)
{
  Geometry g;
  std::string report;
  auto bad = kSteer;
  bad[2] = "no_such_joint";
  EXPECT_FALSE(geometryFromUrdf(roverUrdf(), "base_footprint", bad, kDrive, 0.0, g, report));
  EXPECT_NE(report.find("no_such_joint"), std::string::npos) << report;
}

// ---- kinematically consistent swerve ---------------------------------------
namespace
{
// Angle between the module's ACTUAL motion (angle, signed speed) and the
// rigid-body velocity of its pivot for the twist.
double motionError(const Geometry & g, size_t i, const ModuleTarget & m,
  double vx, double vy, double wz)
{
  const double ux = vx - wz * g.pivot[i][1], uy = vy + wz * g.pivot[i][0];
  const double mx = std::cos(m.angle_rad) * m.speed_ms, my = std::sin(m.angle_rad) * m.speed_ms;
  return std::abs(std::atan2(mx * uy - my * ux, mx * ux + my * uy));
}
}  // namespace

TEST(Consistent, EveryModuleFollowsTheSameTwistFromAnyStartingAngle)
{
  Geometry g = rover();
  g.steer_limit_rad = 1.50;
  const double hyst = 0.17;
  unsigned seed = 7;
  auto rnd = [&seed]() {seed = seed * 1103515245u + 12345u; return (seed >> 8) / double(1 << 24);};
  for (int k = 0; k < 2000; ++k) {
    const double vx = rnd() - 0.5, vy = rnd() - 0.5, wz = 2.0 * rnd() - 1.0;
    Targets prev;
    for (auto & m : prev) {m.angle_rad = (2.0 * rnd() - 1.0) * g.steer_limit_rad;}
    const auto t = consistentSwerve(g, vx, vy, wz, prev, hyst);
    for (size_t i = 0; i < kNumWheels; ++i) {
      EXPECT_LE(std::abs(t[i].angle_rad), g.steer_limit_rad + 1e-12);
      // exact, except a clamp of at most the hysteresis at the +/-limit band
      EXPECT_LE(motionError(g, i, t[i], vx, vy, wz), hyst + 1e-9);
    }
  }
}

TEST(Consistent, BoundaryWobbleDoesNotFlipTheModule)
{
  // A direction wobbling across 90 deg keeps the module where it is (clamped)
  // instead of swinging +86 <-> -86 deg.
  const double lim = 1.50, hyst = 0.17;
  auto m = resolveBranch(rad(91.0), 1.0, lim, lim, hyst);
  EXPECT_NEAR(m.angle_rad, lim, 1e-12);
  EXPECT_GT(m.speed_ms, 0.0);
  m = resolveBranch(rad(89.0), 1.0, -lim, lim, hyst);   // seen from the other side
  EXPECT_NEAR(m.angle_rad, -lim, 1e-12);
  EXPECT_LT(m.speed_ms, 0.0);
  // Well past the band it has to take the other solution.
  m = resolveBranch(rad(110.0), 1.0, lim, lim, hyst);
  EXPECT_NEAR(m.angle_rad, rad(-70.0), 1e-9);
  EXPECT_LT(m.speed_ms, 0.0);
}

TEST(Consistent, ReversingDoesNotSwingTheModules)
{
  const Geometry g = rover();
  Targets prev{};
  const auto fwd = consistentSwerve(g, 0.3, 0.0, 0.2, prev, 0.17);
  const auto back = consistentSwerve(g, -0.3, 0.0, -0.2, fwd, 0.17);
  for (size_t i = 0; i < kNumWheels; ++i) {
    EXPECT_NEAR(back[i].angle_rad, fwd[i].angle_rad, 1e-9);   // same angles,
    EXPECT_NEAR(back[i].speed_ms, -fwd[i].speed_ms, 1e-9);    // reversed wheels
  }
}

TEST(Consistent, SyncSlewArrivesTogether)
{
  Targets prev{}, target{};
  target[FL].angle_rad = 1.0;
  target[FR].angle_rad = -0.5;
  target[BL].angle_rad = 0.25;
  const auto step = syncSlew(target, prev, 0.1);
  // every module has covered the same FRACTION of its swing
  EXPECT_NEAR(step[FL].angle_rad, 0.1, 1e-12);
  EXPECT_NEAR(step[FR].angle_rad, -0.05, 1e-12);
  EXPECT_NEAR(step[BL].angle_rad, 0.025, 1e-12);
  EXPECT_NEAR(step[BR].angle_rad, 0.0, 1e-12);
}

TEST(Consistent, AlignmentFactorIsOneDriveScaleForAll)
{
  EXPECT_DOUBLE_EQ(alignmentFactor(0.05, 0.10, 0.35), 1.0);
  EXPECT_DOUBLE_EQ(alignmentFactor(0.40, 0.10, 0.35), 0.0);
  EXPECT_NEAR(alignmentFactor(0.225, 0.10, 0.35), 0.5, 1e-12);
}
