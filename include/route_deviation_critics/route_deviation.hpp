#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace route_deviation_critics
{
struct RouteDeviationParams
{
  double filter_dist = 0.3;          ///< Preferred corridor half-width [m].
  double max_route_deviation = 1.0;  ///< Outer corridor half-width, a hard limit [m].
  double route_start_window = 1.0;   ///< Route length searched for the robot's projection [m].
  double projection_margin = 0.3;    ///< Route window around a pose's expected progress [m].
};

struct RouteProjection
{
  bool valid = false;
  double distance_along_route = 0.0;  ///< Distance along the route to the closest point [m].
  double lateral = 0.0;               ///< Signed offset, positive left of the route [m].
  double distance = 0.0;              ///< |lateral| [m].
};

/**
 * @brief Arc-length parameterised polyline that scores how far poses stray from it.
 *
 * The first and last segments extend past the route ends: a controller's plan is cut at the robot and at the local
 * costmap edge, and neither cut is a place to steer back to.
 */
class RouteDeviation
{
public:
  explicit RouteDeviation(const RouteDeviationParams& params = {});

  const RouteDeviationParams& params() const
  {
    return params_;
  }

  /** @return False when fewer than two distinct points remain. */
  bool setRoute(const std::vector<geometry_msgs::msg::Point>& path);
  void resetRoute();
  bool isPathEmpty() const
  {
    return path_lengths_.size() < 2;
  }
  double pathLength() const
  {
    return isPathEmpty() ? 0.0 : path_lengths_.back();
  }

  /** Closest point among the segments overlapping [window_start_distance, window_end_distance]; ties go to the smaller distance_along_route. */
  RouteProjection projectPointOntoRouteWithinWindow(double x, double y, double window_start_distance, double window_end_distance) const;

  /** Projection of the robot onto the first route_start_window metres. */
  RouteProjection projectRobot(double x, double y) const
  {
    return projectPointOntoRouteWithinWindow(x, y, 0.0, params_.route_start_window);
  }

  /** (distance / filter_dist)^2 inside the preferred corridor, then a barrier rising towards max_route_deviation. */
  double cost(double distance) const;

  /** Inner band at ±filter_dist and outer band at ±max_route_deviation. */
  visualization_msgs::msg::MarkerArray markers(const std::string& frame,
                                               const builtin_interfaces::msg::Time& stamp) const;

private:
  size_t segmentAt(double distance) const;

  RouteDeviationParams params_;
  std::vector<geometry_msgs::msg::Point> path_;
  std::vector<double> path_lengths_;   // path_lengths_[i] = total distance along the route from path_[0] to path_[i]
};

/** Follows one trajectory along the route, each pose projected near the previous one's progress. */
class RouteTrack
{
public:
  RouteTrack(const RouteDeviation& route, const RouteProjection& start, double start_x, double start_y);

  /** @return False once a pose has no projection or lies beyond max_route_deviation. */
  bool add(double x, double y);

  /** Mean cost of the added poses; 0 when none were added. */
  double meanCost() const;

  double maxDistance() const
  {
    return max_distance_;
  }

private:
  const RouteDeviation& route_;
  double distance_along_route_;
  double previous_x_;
  double previous_y_;
  double cost_sum_ = 0.0;
  double max_distance_ = 0.0;
  size_t count_ = 0;
};

}  // namespace route_deviation_critics
