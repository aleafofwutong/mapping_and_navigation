#ifndef SENTRY_SIMULATION__MODEL_HPP_
#define SENTRY_SIMULATION__MODEL_HPP_

#include <optional>
#include <vector>

namespace sentry_simulation
{

struct Point2
{
  double x{0.0};
  double y{0.0};
};

struct Point3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Rectangle
{
  double min_x{0.0};
  double min_y{0.0};
  double max_x{0.0};
  double max_y{0.0};
};

struct Box3
{
  double min_x{0.0};
  double min_y{0.0};
  double min_z{0.0};
  double max_x{0.0};
  double max_y{0.0};
  double max_z{0.0};
};

/// Normalize an angle to the half-open interval [-pi, pi).
double normalizeAngle(double angle);

/// Move current toward target by at most max_acceleration * dt.
double approachVelocity(
  double current, double target, double max_acceleration, double dt);

/// Return the first forward ray distance to a filled axis-aligned rectangle.
std::optional<double> rayRectangleDistance(
  const Point2 & origin, const Point2 & direction, const Rectangle & rectangle);

/// Return the first forward ray distance to a filled axis-aligned 3D box.
std::optional<double> rayBoxDistance(
  const Point3 & origin, const Point3 & direction, const Box3 & box);

/// Return the first ray distance to one of the four room boundary segments.
std::optional<double> rayRoomBoundaryDistance(
  const Point2 & origin, const Point2 & direction, const Rectangle & room);

/// Conservatively test a circular robot against room bounds and rectangular obstacles.
bool isCircleCollisionFree(
  const Point2 & center, double radius, const Rectangle & room,
  const std::vector<Rectangle> & obstacles);

/// Test whether a center-point motion crosses a rectangle expanded by robot_radius.
bool segmentIntersectsExpandedRectangle(
  const Point2 & start, const Point2 & end, const Rectangle & rectangle,
  double robot_radius);

}  // namespace sentry_simulation

#endif  // SENTRY_SIMULATION__MODEL_HPP_
