// Inverse and forward kinematics for a 4-wheel independent-steering rover.
//
// Body frame: x forward, y left, angles CCW-positive, so a positive steering
// angle points the wheel left and positive omega turns the rover left.
//
// GEOMETRY IS PER MODULE, NOT A RECTANGLE
// ---------------------------------------
// The rover's axles are NOT symmetric about base_link (+0.371 / -0.519 m), and
// each wheel's centre plane sits slightly outboard of its steering axis. A
// "wheelbase x track rectangle centred on the origin" model gets both wrong:
//   * rotation would happen about the midpoint of the axles rather than about
//     base_link, which is the point Nav2 is commanding;
//   * wheel odometry averaged over the four modules would read every turn as
//     a phantom sideways velocity, because the modules' centroid is not at the
//     origin.
// So each module carries its own steering-axis position and wheel offset, and
// the controller fills them in from robot_description (urdf_geometry.hpp).
//
// THE WHEEL OFFSET, EXACTLY
// -------------------------
// A wheel whose centre plane is offset d along the module's own lateral axis l
// sits at  pivot + d*l(theta).  Rotating the body at omega moves that contact
// point by omega x (d*l) = -omega*d*h, which is purely ALONG the wheel heading
// h. Two consequences, both exact:
//   * the steering angle is set by the velocity of the PIVOT, not the wheel;
//   * the rolling speed is  v_pivot . h - omega*d.
// Ignoring the second makes wheels on opposite sides of a spot turn fight.
//
// Four modes, all of which reduce to "give me a per-module velocity vector,
// then convert that to (angle, speed)":
//
//   SWERVE     free (vx, vy, omega), every module solved independently
//   ACKERMANN  car-like: the ICR is placed by the front/rear virtual steer
//              angles and every wheel is aimed at it, so nothing scrubs
//   SPOT       ICR at the base frame origin: pure rotation in place
//   CRAB       every module at the same angle, every wheel at the same speed
//
// The +/-90 deg steering limit is enforced by FLIPPING, not clamping: a module
// asked to point backwards is pointed the other way with its drive speed
// negated. That is exact, not an approximation -- a wheel at +120 deg spinning
// forward is the same motion as a wheel at -60 deg spinning backward.
//
// Everything here is in BODY terms (CCW angles, forward-positive speeds).
// Converting to joint coordinates, whose directions come from the URDF axes,
// is the controller's job, at the interface boundary.
//
// Header-only and free of ROS, so it can be unit tested directly.
#ifndef ROVER_CONTROL__SWERVE_KINEMATICS_HPP_
#define ROVER_CONTROL__SWERVE_KINEMATICS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace rover_control
{

enum class Mode {SWERVE, ACKERMANN, SPOT, CRAB};

inline const char * toString(Mode m)
{
  switch (m) {
    case Mode::SWERVE: return "swerve";
    case Mode::ACKERMANN: return "ackermann";
    case Mode::SPOT: return "spot";
    case Mode::CRAB: return "crab";
  }
  return "swerve";
}

inline bool fromString(const std::string & s, Mode & out)
{
  if (s == "swerve") {out = Mode::SWERVE; return true;}
  if (s == "ackermann") {out = Mode::ACKERMANN; return true;}
  if (s == "spot") {out = Mode::SPOT; return true;}
  if (s == "crab") {out = Mode::CRAB; return true;}
  return false;
}

constexpr double kEps = 1e-6;
constexpr size_t kNumWheels = 4;
/// Index order used everywhere: FL, FR, BL, BR.
enum Wheel {FL = 0, FR = 1, BL = 2, BR = 3};

using PerWheel = std::array<double, kNumWheels>;

struct Geometry
{
  /// Steering-axis (x, y) of each module in the base frame [m].
  std::array<std::array<double, 2>, kNumWheels> pivot{{
    {{+0.30, +0.25}}, {{+0.30, -0.25}}, {{-0.30, +0.25}}, {{-0.30, -0.25}}}};
  /// Offset of the wheel centre plane from the steering axis, along the
  /// module's own lateral axis: + = toward +y when the module points ahead.
  PerWheel wheel_offset_m{{0.0, 0.0, 0.0, 0.0}};
  double wheel_radius_m{0.11};
  double steer_limit_rad{M_PI / 2};
  // Beyond this virtual front-wheel angle the Ackermann rotation centre moves
  // inside the track and the inner module must swing past -90 deg. That is the
  // correct solution but a violent one, so the usable range is capped; use
  // SPOT or SWERVE for anything tighter.
  double ackermann_max_steer_rad{M_PI / 4};

  /// Joint direction relative to the body convention, from the URDF axes:
  /// joint_position = steer_sign * body_angle, joint_velocity = drive_sign *
  /// wheel_speed / radius. Unused by the kinematics themselves.
  PerWheel steer_sign{{1.0, 1.0, 1.0, 1.0}};
  PerWheel drive_sign{{1.0, 1.0, 1.0, 1.0}};

  double frontAxleX() const {return 0.5 * (pivot[FL][0] + pivot[FR][0]);}
  double rearAxleX() const {return 0.5 * (pivot[BL][0] + pivot[BR][0]);}
};

/// A plain rectangle centred on the origin with no wheel offset. For tests and
/// for describing an idealised rover; the real one comes from the URDF.
inline Geometry rectangle(double wheelbase_m, double track_m, double wheel_radius_m)
{
  Geometry g;
  const double L = wheelbase_m / 2.0, W = track_m / 2.0;
  g.pivot = {{{{+L, +W}}, {{+L, -W}}, {{-L, +W}}, {{-L, -W}}}};
  g.wheel_radius_m = wheel_radius_m;
  return g;
}

struct ModuleTarget
{
  double angle_rad{0.0};      // steering angle in the body frame
  double speed_ms{0.0};       // signed wheel ground speed
};

using Targets = std::array<ModuleTarget, kNumWheels>;

/// Velocity vector -> (angle within +/-limit, signed speed).
inline ModuleTarget fromVector(double vx, double vy, double limit_rad)
{
  ModuleTarget m;
  double speed = std::hypot(vx, vy);
  if (speed < kEps) {return m;}
  double ang = std::atan2(vy, vx);
  if (ang > M_PI / 2) {
    ang -= M_PI;
    speed = -speed;
  } else if (ang < -M_PI / 2) {
    ang += M_PI;
    speed = -speed;
  }
  if (std::abs(ang) > limit_rad) {ang = std::copysign(limit_rad, ang);}
  m.angle_rad = ang;
  m.speed_ms = speed;
  return m;
}

/// Zero speed but keep the previous angle, so a released joystick does not
/// snap the wheels back to straight.
inline Targets hold(const Targets & prev)
{
  Targets t = prev;
  for (auto & m : t) {m.speed_ms = 0.0;}
  return t;
}

/// Rigid-body motion about the base origin: aim each module along its pivot's
/// velocity, then correct the rolling speed for the wheel offset.
inline Targets rigidBody(const Geometry & g, double vx, double vy, double omega)
{
  Targets out;
  for (size_t i = 0; i < kNumWheels; ++i) {
    const auto & p = g.pivot[i];
    auto m = fromVector(vx - omega * p[1], vy + omega * p[0], g.steer_limit_rad);
    m.speed_ms -= omega * g.wheel_offset_m[i];
    out[i] = m;
  }
  return out;
}

inline Targets swerve(const Geometry & g, double vx, double vy, double omega,
  const Targets & prev)
{
  if (std::abs(vx) < kEps && std::abs(vy) < kEps && std::abs(omega) < kEps) {
    return hold(prev);
  }
  return rigidBody(g, vx, vy, omega);
}

inline Targets spot(const Geometry & g, double omega, const Targets & prev)
{
  if (std::abs(omega) < kEps) {return hold(prev);}
  return rigidBody(g, 0.0, 0.0, omega);
}

inline Targets crab(const Geometry & g, double heading_rad, double speed_ms)
{
  const double a = std::clamp(heading_rad, -g.steer_limit_rad, g.steer_limit_rad);
  Targets out;
  for (auto & m : out) {
    m.angle_rad = a;
    m.speed_ms = speed_ms;
  }
  return out;
}

/// steer_rad is the virtual front-axle-centre wheel angle (+ = left turn).
/// rear_ratio scales the rear virtual angle: 0 = front-steer only,
/// -1 = full counter-steer (tightest turn).
///
/// Unlike the velocity modes the angle is commanded directly, so the modules
/// follow it even at zero speed -- aim first, roll afterwards.
inline Targets ackermann(const Geometry & g, double steer_rad, double speed_ms,
  double rear_ratio)
{
  const double cap = std::min(g.steer_limit_rad, g.ackermann_max_steer_rad);
  const double df = std::clamp(steer_rad, -cap, cap);
  const double dr = std::clamp(steer_rad * rear_ratio, -cap, cap);
  const double xf = g.frontAxleX();
  const double L = xf - g.rearAxleX();

  Targets out;
  if (std::abs(df - dr) < 1e-4) {           // parallel axles -> crab / straight
    for (auto & m : out) {m.angle_rad = df; m.speed_ms = speed_ms;}
    return out;
  }
  const double denom = std::sin(df) - std::cos(df) * std::tan(dr);
  if (std::abs(denom) < kEps || std::abs(L) < kEps) {
    for (auto & m : out) {m.speed_ms = speed_ms;}
    return out;
  }
  // The ICR is where the normals to the two virtual axle wheels meet. The
  // front one passes through the front axle centre (xf, 0), which is NOT at
  // +L/2 on this rover.
  const double s = L / denom;
  const double icr_x = xf - s * std::sin(df);
  const double icr_y = s * std::cos(df);
  if (std::abs(icr_y) < kEps) {
    for (auto & m : out) {m.speed_ms = speed_ms;}
    return out;
  }
  // Solve the geometry at unit speed then scale, so the angles stay valid when
  // the rover is standing still.
  const double unit = (std::abs(speed_ms) < kEps) ? 1.0 : speed_ms;
  const double omega = unit / icr_y;
  const double scale = (std::abs(speed_ms) < kEps) ? 0.0 : 1.0;
  for (size_t i = 0; i < kNumWheels; ++i) {
    const auto & p = g.pivot[i];
    auto m = fromVector(
      -omega * (p[1] - icr_y), omega * (p[0] - icr_x), g.steer_limit_rad);
    m.speed_ms = (m.speed_ms - omega * g.wheel_offset_m[i]) * scale;
    out[i] = m;
  }
  return out;
}

// ---------------------------------------------------------------------------
// KINEMATICALLY CONSISTENT SWERVE (the controller's swerve / spot path)
// ---------------------------------------------------------------------------
// The four modules are only a valid rigid-body configuration when every one of
// them is aimed along the velocity of its own pivot for ONE common twist, i.e.
// all wheel normals meet in one instantaneous centre of rotation. Anything else
// - FL at +45 deg while FR sits at -45 deg in the middle of a forward move -
// makes the wheels fight each other: they scrub, the chassis jerks, and a
// module swinging the long way round can run into its +/-90 deg stop.
//
// Per-module tricks break that. Holding a slow module's angle, flipping one
// module at the +/-limit boundary on its own, slewing each module at its own
// rate and gating each wheel's drive on its own error all leave the set of
// four momentarily inconsistent. So here:
//   1. every angle comes from the same twist (resolveBranch only chooses which
//      of the two EQUIVALENT solutions - (a, +v) or (a +/- 180, -v) - to use,
//      which never changes the motion);
//   2. steering moves are slewed TOGETHER (syncSlew): all modules start and
//      arrive at the same time;
//   3. the drive is scaled by ONE factor for all wheels (alignmentFactor),
//      which is the same as scaling the twist, so the wheel speeds stay a
//      rigid-body set even while the steering catches up.

inline double wrapAngle(double a) {return std::atan2(std::sin(a), std::cos(a));}

/// A module velocity of direction `dir` and magnitude `mag` (>= 0), expressed
/// as an angle the module can reach (+/-limit) and a signed speed. Of the two
/// equivalent solutions the one nearer the current angle `prev` is taken.
/// Directions in the narrow band between the limit and 90 deg cannot be
/// reached exactly: they are clamped to the limit, but only while that costs
/// less than `hysteresis`; otherwise the module must take the other solution.
/// That band is what keeps a direction wobbling around 90 deg from flipping
/// the module +86 <-> -86 deg every cycle.
inline ModuleTarget resolveBranch(double dir, double mag, double prev, double limit,
  double hysteresis)
{
  const double a[2] = {wrapAngle(dir), wrapAngle(dir + M_PI)};
  const double v[2] = {mag, -mag};
  // One of the two always lies within +/-90 deg, so the smaller overshoot is
  // at most 90 deg - limit; the tolerance can never be tighter than that.
  const double tol = std::max(hysteresis, M_PI / 2 - limit + 1e-9);
  int best = -1;
  double best_dist = 0.0;
  for (int k = 0; k < 2; ++k) {
    const double over = std::abs(a[k]) - limit;
    if (over > tol) {continue;}
    const double reach = std::clamp(a[k], -limit, limit);
    const double dist = std::abs(reach - prev);
    if (best < 0 || dist < best_dist) {best = k; best_dist = dist;}
  }
  ModuleTarget m;
  m.angle_rad = std::clamp(a[best], -limit, limit);
  m.speed_ms = v[best];
  return m;
}

/// Rigid-body swerve / spot targets, all four modules from the same twist,
/// each on the branch nearest its previous angle. A zero twist holds the
/// angles. A module sitting exactly on the rotation centre has no direction:
/// it keeps its angle at zero speed.
inline Targets consistentSwerve(const Geometry & g, double vx, double vy, double omega,
  const Targets & prev, double hysteresis)
{
  if (std::abs(vx) < kEps && std::abs(vy) < kEps && std::abs(omega) < kEps) {
    return hold(prev);
  }
  Targets out;
  for (size_t i = 0; i < kNumWheels; ++i) {
    const auto & p = g.pivot[i];
    const double ux = vx - omega * p[1];
    const double uy = vy + omega * p[0];
    const double mag = std::hypot(ux, uy);
    if (mag < kEps) {
      out[i].angle_rad = prev[i].angle_rad;
      out[i].speed_ms = 0.0;
      continue;
    }
    auto m = resolveBranch(std::atan2(uy, ux), mag, prev[i].angle_rad,
        g.steer_limit_rad, hysteresis);
    m.speed_ms -= omega * g.wheel_offset_m[i];
    out[i] = m;
  }
  return out;
}

/// Move every steering setpoint from `prev` toward `target` by at most
/// `max_step`, all modules scaled TOGETHER so they arrive at the same time.
/// Speeds are taken from `target`.
inline Targets syncSlew(const Targets & target, const Targets & prev, double max_step)
{
  double worst = 0.0;
  for (size_t i = 0; i < kNumWheels; ++i) {
    worst = std::max(worst, std::abs(target[i].angle_rad - prev[i].angle_rad));
  }
  if (worst <= max_step || max_step <= 0.0) {return target;}
  const double k = max_step / worst;
  Targets out = target;
  for (size_t i = 0; i < kNumWheels; ++i) {
    out[i].angle_rad = prev[i].angle_rad + (target[i].angle_rad - prev[i].angle_rad) * k;
  }
  return out;
}

/// One drive scale for ALL wheels from the WORST steering error: 1 up to
/// `full`, 0 from `gate` on, linear in between. Scaling every wheel by the
/// same factor scales the twist, so the motion keeps its shape.
inline double alignmentFactor(double worst_err, double full, double gate)
{
  if (worst_err <= full) {return 1.0;}
  if (worst_err >= gate || gate <= full) {return 0.0;}
  return (gate - worst_err) / (gate - full);
}

/// If any module exceeds the speed limit, scale them all by the same factor so
/// the commanded motion keeps its shape.
inline Targets desaturate(Targets t, double max_speed_ms)
{
  double peak = 0.0;
  for (const auto & m : t) {peak = std::max(peak, std::abs(m.speed_ms));}
  if (peak <= max_speed_ms || peak < kEps) {return t;}
  const double k = max_speed_ms / peak;
  for (auto & m : t) {m.speed_ms *= k;}
  return t;
}

struct BodyTwist
{
  double vx{0.0}, vy{0.0}, wz{0.0};
};

/// Forward kinematics: the body twist that best explains the measured module
/// angles and wheel speeds, in the least-squares sense.
///
/// Each module contributes two equations in (vx, vy, wz):
///   along the wheel:   v_pivot . h - wz*d = speed
///   across the wheel:  v_pivot . l        = 0        (no side slip)
/// with v_pivot = (vx - wz*py, vy + wz*px). Solving all eight together is what
/// makes this correct for asymmetric axles; simply averaging the module
/// vectors is only valid when the modules are centred on the origin.
inline BodyTwist bodyTwist(const Geometry & g, const PerWheel & angle_rad,
  const PerWheel & speed_ms)
{
  double N[3][3] = {{0.0}}, r[3] = {0.0};
  auto add = [&N, &r](double a0, double a1, double a2, double b) {
      const double a[3] = {a0, a1, a2};
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {N[i][j] += a[i] * a[j];}
        r[i] += a[i] * b;
      }
    };
  for (size_t i = 0; i < kNumWheels; ++i) {
    const double c = std::cos(angle_rad[i]), s = std::sin(angle_rad[i]);
    const double px = g.pivot[i][0], py = g.pivot[i][1], d = g.wheel_offset_m[i];
    add(c, s, px * s - py * c - d, speed_ms[i]);
    add(-s, c, px * c + py * s, 0.0);
  }
  auto det3 = [](const double M[3][3]) {
      return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) -
             M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
             M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    };
  const double D = det3(N);
  BodyTwist out;
  if (std::abs(D) < 1e-12) {return out;}
  double x[3];
  for (int k = 0; k < 3; ++k) {       // Cramer's rule: replace column k with r
    double M[3][3];
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {M[i][j] = (j == k) ? r[i] : N[i][j];}
    }
    x[k] = det3(M) / D;
  }
  out.vx = x[0];
  out.vy = x[1];
  out.wz = x[2];
  return out;
}

inline double msToRads(const Geometry & g, double speed_ms)
{
  return (g.wheel_radius_m < kEps) ? 0.0 : speed_ms / g.wheel_radius_m;
}
inline double radsToMs(const Geometry & g, double rads) {return rads * g.wheel_radius_m;}

}  // namespace rover_control
#endif  // ROVER_CONTROL__SWERVE_KINEMATICS_HPP_
