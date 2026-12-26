// Read the drivetrain geometry out of robot_description.
//
// The URDF is the single source of truth for where the wheels are. Copying the
// numbers into a controller YAML is how this rover ended up driving on a
// 0.60 x 0.50 m placeholder rectangle while the real one is asymmetric and
// 0.70 m wide, so the controller derives everything here instead:
//
//   steering axis (x, y)   origin of each steering joint, in the base frame
//   wheel offset           wheel centre minus steering axis, along y at zero
//                          steer; the centre is the wheel's cylinder
//                          collision origin when it has one
//   wheel radius           that cylinder's radius
//   steer_sign             +1 if the steering joint axis points up (+z)
//   drive_sign             +1 if the drive joint axis is +y (so a positive
//                          joint velocity rolls the wheel forward)
//
// All joints are evaluated at zero, which for the passive rocker is also its
// nominal pose.
#ifndef ROVER_CONTROL__URDF_GEOMETRY_HPP_
#define ROVER_CONTROL__URDF_GEOMETRY_HPP_

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "rover_control/swerve_kinematics.hpp"
#include "urdf/model.h"

namespace rover_control
{

namespace detail
{
struct Frame
{
  urdf::Rotation R;   // identity by default
  urdf::Vector3 p;    // zero by default
};

/// Pose of `link` in `base`, walking parent joints at zero position.
inline bool linkInBase(
  const urdf::Model & model, const std::string & link, const std::string & base,
  Frame & out, std::string & err)
{
  Frame acc;
  auto l = model.getLink(link);
  if (!l) {err = "link '" + link + "' not in the URDF"; return false;}
  while (l->name != base) {
    const auto j = l->parent_joint;
    if (!j) {err = "'" + link + "' is not below '" + base + "'"; return false;}
    const auto & o = j->parent_to_joint_origin_transform;
    // parent <- child:  p_parent = R_o * p_child + t_o
    urdf::Vector3 rp = o.rotation * acc.p;
    acc.p = urdf::Vector3(rp.x + o.position.x, rp.y + o.position.y, rp.z + o.position.z);
    acc.R = o.rotation * acc.R;
    l = model.getLink(j->parent_link_name);
    if (!l) {err = "broken chain above '" + link + "'"; return false;}
  }
  out = acc;
  return true;
}

inline double signOf(double v, double tol) {return v > tol ? 1.0 : (v < -tol ? -1.0 : 0.0);}
}  // namespace detail

/// Fills the geometry fields of `g` (pivots, offsets, radius, signs); leaves
/// the limits alone. `radius_override` > 0 replaces the URDF radius, for tread
/// wear. On failure returns false and explains why in `report`; on success
/// `report` is a human-readable summary worth logging.
inline bool geometryFromUrdf(
  const std::string & urdf_xml, const std::string & base_frame,
  const std::vector<std::string> & steer_joints, const std::vector<std::string> & drive_joints,
  double radius_override, Geometry & g, std::string & report)
{
  static const char * kNames[kNumWheels] = {"FL", "FR", "BL", "BR"};
  urdf::Model model;
  if (urdf_xml.empty() || !model.initString(urdf_xml)) {
    report = "robot_description is empty or does not parse";
    return false;
  }
  if (steer_joints.size() != kNumWheels || drive_joints.size() != kNumWheels) {
    report = "need four steering and four drive joints";
    return false;
  }

  Geometry out = g;
  std::string text;
  double radius = -1.0;
  for (size_t i = 0; i < kNumWheels; ++i) {
    const auto sj = model.getJoint(steer_joints[i]);
    const auto dj = model.getJoint(drive_joints[i]);
    if (!sj || !dj) {
      report = "joint '" + (sj ? drive_joints[i] : steer_joints[i]) + "' not in the URDF";
      return false;
    }
    detail::Frame steer, wheel;
    std::string err;
    if (!detail::linkInBase(model, sj->child_link_name, base_frame, steer, err) ||
      !detail::linkInBase(model, dj->child_link_name, base_frame, wheel, err))
    {
      report = err;
      return false;
    }

    const urdf::Vector3 sax = steer.R * sj->axis;
    const double ssign = detail::signOf(sax.z, 0.99);
    if (ssign == 0.0) {
      report = steer_joints[i] + " axis is not vertical in " + base_frame;
      return false;
    }
    const urdf::Vector3 dax = wheel.R * dj->axis;
    const double dsign = detail::signOf(dax.y, 0.99);
    if (dsign == 0.0) {
      report = drive_joints[i] + " axis is not along y at zero steer";
      return false;
    }

    // Wheel centre and radius from the cylinder collision, if there is one.
    urdf::Vector3 centre = wheel.p;
    double r = -1.0;
    const auto link = model.getLink(dj->child_link_name);
    if (link && link->collision && link->collision->geometry &&
      link->collision->geometry->type == urdf::Geometry::CYLINDER)
    {
      const auto cyl = std::static_pointer_cast<urdf::Cylinder>(link->collision->geometry);
      r = cyl->radius;
      const urdf::Vector3 off = wheel.R * link->collision->origin.position;
      centre = urdf::Vector3(centre.x + off.x, centre.y + off.y, centre.z + off.z);
    }
    if (radius_override > kEps) {r = radius_override;}
    if (r <= kEps) {
      report = drive_joints[i] + ": no cylinder collision to read a radius from; "
        "set wheel_radius";
      return false;
    }
    if (radius > 0.0 && std::abs(r - radius) > 1e-4) {
      report = "wheel radii differ between modules; the kinematics assume one radius";
      return false;
    }
    radius = r;

    out.pivot[i] = {{steer.p.x, steer.p.y}};
    out.wheel_offset_m[i] = centre.y - steer.p.y;
    out.steer_sign[i] = ssign;
    out.drive_sign[i] = dsign;

    const double trail = centre.x - steer.p.x;
    char line[256];
    std::snprintf(
      line, sizeof(line),
      "\n  %s  steer axis (%+.4f, %+.4f)  wheel offset %+.4f m  steer %s  drive %s%s",
      kNames[i], steer.p.x, steer.p.y, out.wheel_offset_m[i],
      ssign > 0 ? "+z" : "-z", dsign > 0 ? "+y" : "-y",
      std::abs(trail) > 0.005 ? "  WARNING: wheel trails its steering axis; "
      "caster trail is not modelled" : "");
    text += line;
  }
  out.wheel_radius_m = radius;
  g = out;

  char head[160];
  std::snprintf(
    head, sizeof(head), "from robot_description (base %s): radius %.4f m, axles x %+.4f / %+.4f",
    base_frame.c_str(), radius, out.frontAxleX(), out.rearAxleX());
  report = std::string(head) + text;
  return true;
}

}  // namespace rover_control
#endif  // ROVER_CONTROL__URDF_GEOMETRY_HPP_
