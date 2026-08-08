#include "sentry_simulation/model.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace sentry_simulation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(ModelTest, NormalizesAnglesToHalfOpenInterval)
{
  EXPECT_NEAR(normalizeAngle(3.0 * kPi), -kPi, 1.0e-12);
  EXPECT_NEAR(normalizeAngle(-3.0 * kPi), -kPi, 1.0e-12);
  EXPECT_NEAR(normalizeAngle(2.0 * kPi + 0.25), 0.25, 1.0e-12);
}

TEST(ModelTest, FindsForwardRectangleIntersection)
{
  const Rectangle rectangle{2.0, -1.0, 4.0, 1.0};
  const auto hit = rayRectangleDistance({0.0, 0.0}, {1.0, 0.0}, rectangle);
  ASSERT_TRUE(hit.has_value());
  EXPECT_DOUBLE_EQ(*hit, 2.0);

  EXPECT_FALSE(
    rayRectangleDistance({0.0, 2.0}, {1.0, 0.0}, rectangle).has_value());
  EXPECT_FALSE(
    rayRectangleDistance({0.0, 0.0}, {-1.0, 0.0}, rectangle).has_value());
}

TEST(ModelTest, FindsForwardBoxIntersectionInThreeDimensions)
{
  const Box3 box{2.0, -1.0, 0.0, 4.0, 1.0, 1.0};
  const auto hit = rayBoxDistance(
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.0}, box);
  ASSERT_TRUE(hit.has_value());
  EXPECT_DOUBLE_EQ(*hit, 2.0);

  EXPECT_FALSE(
    rayBoxDistance({0.0, 0.0, 1.5}, {1.0, 0.0, 0.0}, box).has_value());
  EXPECT_FALSE(
    rayBoxDistance({0.0, 0.0, 0.5}, {-1.0, 0.0, 0.0}, box).has_value());
}

TEST(ModelTest, ApproachesVelocityWithoutOvershoot)
{
  EXPECT_DOUBLE_EQ(approachVelocity(0.0, 2.0, 3.0, 0.25), 0.75);
  EXPECT_DOUBLE_EQ(approachVelocity(1.8, 2.0, 3.0, 0.25), 2.0);
  EXPECT_DOUBLE_EQ(approachVelocity(1.0, -1.0, 2.0, 0.5), 0.0);
}

TEST(ModelTest, RejectsWallObstacleAndSweptCollisions)
{
  const Rectangle room{-5.0, -4.0, 5.0, 4.0};
  const std::vector<Rectangle> obstacles{{1.0, -0.5, 2.0, 0.5}};
  EXPECT_TRUE(isCircleCollisionFree({0.0, 0.0}, 0.25, room, obstacles));
  EXPECT_FALSE(isCircleCollisionFree({4.9, 0.0}, 0.25, room, obstacles));
  EXPECT_FALSE(isCircleCollisionFree({0.8, 0.0}, 0.25, room, obstacles));
  EXPECT_TRUE(segmentIntersectsExpandedRectangle(
    {0.0, 0.0}, {3.0, 0.0}, obstacles.front(), 0.25));
}

}  // namespace
}  // namespace sentry_simulation
