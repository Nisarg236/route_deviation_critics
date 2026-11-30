#include <gtest/gtest.h>

#include "route_deviation_critics/route_deviation.hpp"

namespace
{
std::vector<geometry_msgs::msg::Point> makePath(const std::vector<double>& xs, const std::vector<double>& ys)
{
  std::vector<geometry_msgs::msg::Point> path(xs.size());
  for (size_t i = 0; i < xs.size(); ++i)
  {
    path[i].x = xs[i];
    path[i].y = ys[i];
  }
  return path;
}
}  // namespace

namespace
{
using route_deviation_critics::RouteDeviation;
using route_deviation_critics::RouteDeviationParams;
using route_deviation_critics::RouteTrack;

RouteDeviation straightRoute()
{
  RouteDeviationParams params;
  params.filter_dist = 0.3;
  params.max_route_deviation = 0.6;
  RouteDeviation route(params);
  route.setRoute(makePath({ 0.0, 1.0, 2.0, 3.0 }, { 0.0, 0.0, 0.0, 0.0 }));
  return route;
}

TEST(RouteDeviation, CostIsQuadraticInsideTheInnerBand)
{
  const RouteDeviation route = straightRoute();
  EXPECT_DOUBLE_EQ(route.cost(0.0), 0.0);
  EXPECT_DOUBLE_EQ(route.cost(0.15), 0.25);
  EXPECT_DOUBLE_EQ(route.cost(-0.3), 1.0);
}

TEST(RouteDeviation, CostRisesTowardsTheOuterBand)
{
  const RouteDeviation route = straightRoute();
  EXPECT_DOUBLE_EQ(route.cost(0.45), 2.0);
  EXPECT_GT(route.cost(0.59), 20.0);
}

TEST(RouteDeviation, ProjectionIsSignedLeftPositive)
{
  const RouteDeviation route = straightRoute();
  const auto left = route.projectRobot(0.5, 0.2);
  ASSERT_TRUE(left.valid);
  EXPECT_DOUBLE_EQ(left.distance_along_route, 0.5);
  EXPECT_DOUBLE_EQ(left.lateral, 0.2);
  EXPECT_DOUBLE_EQ(route.projectRobot(0.5, -0.2).lateral, -0.2);
}

TEST(RouteDeviation, EndsExtendAlongTheRoute)
{
  const RouteDeviation route = straightRoute();
  const auto beyond = route.projectPointOntoRouteWithinWindow(4.0, 0.1, 2.5, 4.0);
  ASSERT_TRUE(beyond.valid);
  EXPECT_NEAR(beyond.distance, 0.1, 1e-12);
}

TEST(RouteTrack, RejectsATrajectoryLeavingTheOuterBand)
{
  const RouteDeviation route = straightRoute();
  RouteTrack track(route, route.projectRobot(0.0, 0.0), 0.0, 0.0);
  EXPECT_TRUE(track.add(0.5, 0.2));
  EXPECT_FALSE(track.add(1.0, 0.7));
}

TEST(RouteTrack, ScoresTheMeanCost)
{
  const RouteDeviation route = straightRoute();
  RouteTrack track(route, route.projectRobot(0.0, 0.0), 0.0, 0.0);
  ASSERT_TRUE(track.add(0.5, 0.0));
  ASSERT_TRUE(track.add(1.0, 0.3));
  EXPECT_DOUBLE_EQ(track.meanCost(), 0.5);
}

TEST(RouteTrack, DoesNotSnapToALaterPartOfALoopingRoute)
{
  RouteDeviationParams params;
  params.filter_dist = 0.3;
  params.max_route_deviation = 0.6;
  RouteDeviation route(params);
  route.setRoute(makePath({ 0.0, 2.0, 2.0, 0.0 }, { 0.0, 0.0, 0.5, 0.5 }));
  RouteTrack track(route, route.projectRobot(0.0, 0.0), 0.0, 0.0);
  ASSERT_TRUE(track.add(0.5, 0.4));
  EXPECT_GT(track.maxDistance(), 0.39);
}

}  // namespace
