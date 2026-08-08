#include "sentry_simulation/model.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sentry_simulation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1.0e-12;

bool updateSlab(
  double origin, double direction, double slab_min, double slab_max,
  double & near_distance, double & far_distance)
{
  if (std::abs(direction) < kEpsilon) {
    return origin >= slab_min && origin <= slab_max;
  }

  double first = (slab_min - origin) / direction;
  double second = (slab_max - origin) / direction;
  if (first > second) {
    std::swap(first, second);
  }

  near_distance = std::max(near_distance, first);
  far_distance = std::min(far_distance, second);
  return near_distance <= far_distance;
}

Rectangle expandedRectangle(const Rectangle & rectangle, double radius)
{
  return Rectangle{
    rectangle.min_x - radius,
    rectangle.min_y - radius,
    rectangle.max_x + radius,
    rectangle.max_y + radius};
}

}  // namespace

double normalizeAngle(double angle)
{
  double result = std::fmod(angle + kPi, 2.0 * kPi);
  if (result < 0.0) {
    result += 2.0 * kPi;
  }
  return result - kPi;
}

double approachVelocity(
  double current, double target, double max_acceleration, double dt)
{
  if (dt <= 0.0) {
    return current;
  }

  const double max_change = std::max(0.0, max_acceleration) * dt;
  return current + std::clamp(target - current, -max_change, max_change);
}

std::optional<double> rayRectangleDistance(
  const Point2 & origin, const Point2 & direction, const Rectangle & rectangle)
{
  double near_distance = -std::numeric_limits<double>::infinity();
  double far_distance = std::numeric_limits<double>::infinity();

  if (!updateSlab(
      origin.x, direction.x, rectangle.min_x, rectangle.max_x,
      near_distance, far_distance) ||
    !updateSlab(
      origin.y, direction.y, rectangle.min_y, rectangle.max_y,
      near_distance, far_distance) ||
    far_distance < 0.0)
  {
    return std::nullopt;
  }

  return std::max(0.0, near_distance);
}

std::optional<double> rayBoxDistance(
  const Point3 & origin, const Point3 & direction, const Box3 & box)
{
  double near_distance = -std::numeric_limits<double>::infinity();
  double far_distance = std::numeric_limits<double>::infinity();

  if (!updateSlab(
      origin.x, direction.x, box.min_x, box.max_x,
      near_distance, far_distance) ||
    !updateSlab(
      origin.y, direction.y, box.min_y, box.max_y,
      near_distance, far_distance) ||
    !updateSlab(
      origin.z, direction.z, box.min_z, box.max_z,
      near_distance, far_distance) ||
    far_distance < 0.0)
  {
    return std::nullopt;
  }

  return std::max(0.0, near_distance);
}

std::optional<double> rayRoomBoundaryDistance(
  const Point2 & origin, const Point2 & direction, const Rectangle & room)
{
  double best = std::numeric_limits<double>::infinity();

  const auto consider_vertical = [&](double x) {
      if (std::abs(direction.x) < kEpsilon) {
        return;
      }
      const double distance = (x - origin.x) / direction.x;
      const double y = origin.y + distance * direction.y;
      if (distance >= 0.0 && y >= room.min_y && y <= room.max_y) {
        best = std::min(best, distance);
      }
    };
  const auto consider_horizontal = [&](double y) {
      if (std::abs(direction.y) < kEpsilon) {
        return;
      }
      const double distance = (y - origin.y) / direction.y;
      const double x = origin.x + distance * direction.x;
      if (distance >= 0.0 && x >= room.min_x && x <= room.max_x) {
        best = std::min(best, distance);
      }
    };

  consider_vertical(room.min_x);
  consider_vertical(room.max_x);
  consider_horizontal(room.min_y);
  consider_horizontal(room.max_y);

  if (std::isfinite(best)) {
    return best;
  }
  return std::nullopt;
}

bool isCircleCollisionFree(
  const Point2 & center, double radius, const Rectangle & room,
  const std::vector<Rectangle> & obstacles)
{
  if (center.x - radius <= room.min_x || center.x + radius >= room.max_x ||
    center.y - radius <= room.min_y || center.y + radius >= room.max_y)
  {
    return false;
  }

  for (const auto & obstacle : obstacles) {
    const double closest_x = std::clamp(center.x, obstacle.min_x, obstacle.max_x);
    const double closest_y = std::clamp(center.y, obstacle.min_y, obstacle.max_y);
    const double dx = center.x - closest_x;
    const double dy = center.y - closest_y;
    if (dx * dx + dy * dy <= radius * radius) {
      return false;
    }
  }
  return true;
}

bool segmentIntersectsExpandedRectangle(
  const Point2 & start, const Point2 & end, const Rectangle & rectangle,
  double robot_radius)
{
  const Point2 direction{end.x - start.x, end.y - start.y};
  const auto distance = rayRectangleDistance(
    start, direction, expandedRectangle(rectangle, robot_radius));
  return distance.has_value() && *distance <= 1.0;
}

}  // namespace sentry_simulation
