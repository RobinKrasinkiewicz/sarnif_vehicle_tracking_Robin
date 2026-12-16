#pragma once

#include <cmath>
#include <geometry_msgs/msg/quaternion.hpp>

// Solve the dimensionless sine-wave amplitude A' that makes the path length
// ratio match the requested aircraft/GV speed ratio.
double solveAmplitude(double speed_ratio);

// Extract planar yaw from a ROS quaternion. The vehicle tracking code only
// needs the heading component of GV odometry.
double quatToYaw(const geometry_msgs::msg::Quaternion& q);

double radToDeg(double radians);

// Lightweight 2-D math types used by the path generator. Keeping these local
// avoids adding a larger linear algebra dependency for simple frame transforms.
struct Vec2 {
  double x{0.0};
  double y{0.0};

  Vec2() = default;
  Vec2(double x_, double y_) : x(x_), y(y_) {}

  // Defines vector operations
  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(double s) const { return {x * s, y * s}; }
};

struct Mat2 {
  // Row-major storage:
  // [ a  b ]
  // [ c  d ]
  double a{1.0}, b{0.0};
  double c{0.0}, d{1.0};

  // Matrix-vector multiplication
  Vec2 operator*(const Vec2& v) const {
    return {a * v.x + b * v.y,
            c * v.x + d * v.y};
  }

  Mat2 transpose() const {
    return {a, c,
            b, d};
  }
};

// Ground-vehicle-relative frame. The origin is anchored at the GV plus an
// optional forward lead distance, x points along the GV heading, and y points
// to the left of the GV track.
struct GvFrame {
  Mat2 R_LG;     // local to global
  Mat2 R_GL;     // global to local (transpose)
  Vec2 p_anchor; // origin of GV local frame in global
};

// Construct GV local coordinate frame 
inline GvFrame buildGvFrame(
    double x_gv,
    double y_gv,
    double psi_gv, // Yaw in radians 
    double lead_dist) 
{
  GvFrame f;

  // Use to rotate local coordinate system
  const double c = std::cos(psi_gv);
  const double s = std::sin(psi_gv);

  // Local-to-global rotation for a frame whose local x axis follows GV yaw.
  f.R_LG = {
    c, -s,
    s,  c
  };

  // For a pure rotation matrix, the inverse is the transpose.
  // Global-to-local
  f.R_GL = f.R_LG.transpose();

  // Anchor point: GV position plus optional lead along the GV forward axis.
  Vec2 p_gv(x_gv, y_gv);
  f.p_anchor = p_gv + f.R_LG * Vec2(lead_dist, 0.0);

  return f;
}

// Converts global position into coordinates relative to the ground vehicle
inline Vec2 globalToGvLocal(
    const Vec2& p_global,
    const GvFrame& gv)
{
  // Displacement from anhor
  Vec2 r = p_global - gv.p_anchor;
  // Rotate displaement int GV oordinate system
  return gv.R_GL * r;
}

// COnverts position relative to the ground vehile into global coordinates
inline Vec2 gvLocalToGlobal(
    const Vec2& p_local,
    const GvFrame& gv)
{
  // Rotates point into global coordinates and adds anchor position 
  return gv.p_anchor + gv.R_LG * p_local;
}
