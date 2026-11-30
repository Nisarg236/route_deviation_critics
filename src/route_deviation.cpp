#include "route_deviation_critics/route_deviation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <rclcpp/rclcpp.hpp>

namespace route_deviation_critics
{
namespace
{
using visualization_msgs::msg::Marker;
using ColorRGBA = std_msgs::msg::ColorRGBA;

Marker marker(const std::string& frame, const builtin_interfaces::msg::Time& stamp, const std::string& ns, int id,
              int type, double width)
{
  Marker m;
  m.header.frame_id = frame;
  m.header.stamp = stamp;
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = Marker::ADD;
  m.pose.orientation.w = 1.0;
  m.scale.x = width;
  m.scale.y = width;
  m.scale.z = width;
  return m;
}

Marker offsetLine(const std::string& frame, const builtin_interfaces::msg::Time& stamp, int id,
                  const std::vector<geometry_msgs::msg::Point>& path, double offset, const ColorRGBA& color)
{
  Marker line = marker(frame, stamp, "corridor", id, Marker::LINE_STRIP, 0.02);
  line.color = color;
  const size_t point_count = path.size();
  for (size_t i = 0; i < point_count; ++i)
  {
    double normal_x = 0.0;
    double normal_y = 0.0;
    for (size_t segment : { i == 0 ? i : i - 1, i })
    {
      if (segment + 1 >= point_count)
      {
        continue;
      }
      const double dx = path[segment + 1].x - path[segment].x;
      const double dy = path[segment + 1].y - path[segment].y;
      const double length = std::hypot(dx, dy);
      normal_x -= dy / length;
      normal_y += dx / length;
    }
    const double norm = std::hypot(normal_x, normal_y);
    if (norm < 1e-9)
    {
      continue;
    }
    geometry_msgs::msg::Point& point = line.points.emplace_back();
    point.x = path[i].x + offset * normal_x / norm;
    point.y = path[i].y + offset * normal_y / norm;
    point.z = 0.02;
  }
  return line;
}
}  // namespace

RouteDeviation::RouteDeviation(const RouteDeviationParams& params)
{
  const auto logger = rclcpp::get_logger("route_deviation_critics");
  params_ = params;

  if (params_.filter_dist < 0.1)
  {
    RCLCPP_ERROR(logger, "filter_dist %.2f is below 0.1, using 0.1", params_.filter_dist);
    params_.filter_dist = 0.1;
  }
  if (params_.max_route_deviation < params_.filter_dist + 0.1)
  {
    RCLCPP_ERROR(logger, "max_route_deviation %.2f must be at least filter_dist + 0.1, using %.2f",
                 params_.max_route_deviation, params_.filter_dist + 0.1);
    params_.max_route_deviation = params_.filter_dist + 0.1;
  }
  if (params_.route_start_window < 0.1)
  {
    RCLCPP_ERROR(logger, "route_start_window %.2f is below 0.1, using 0.1", params_.route_start_window);
    params_.route_start_window = 0.1;
  }
  if (params_.projection_margin < 0.1)
  {
    RCLCPP_ERROR(logger, "projection_margin %.2f is below 0.1, using 0.1", params_.projection_margin);
    params_.projection_margin = 0.1;
  }
}

bool RouteDeviation::setRoute(const std::vector<geometry_msgs::msg::Point>& path)
{
  resetRoute();
  for (const auto& point_of_path : path)
  {
    // remove duplicates, compare point with previous point, and dont add if point is < 1mm of previous point
    if (!path_.empty() && std::hypot(point_of_path.x - path_.back().x, point_of_path.y - path_.back().y) < 1e-3)
    {
      continue;
    }
    path_lengths_.push_back(path_.empty() ? 0.0 : path_lengths_.back() + std::hypot(point_of_path.x - path_.back().x, point_of_path.y - path_.back().y));
    path_.push_back(point_of_path);
  }
  if (isPathEmpty())
  {
    resetRoute();
    return false;
  }
  return true;
}

void RouteDeviation::resetRoute()
{
  path_.clear();
  path_lengths_.clear();
}

size_t RouteDeviation::segmentAt(double distance) const
{
  const auto it = std::upper_bound(path_lengths_.begin(), path_lengths_.end(), distance);
  const size_t index = it == path_lengths_.begin() ? 0 : static_cast<size_t>(it - path_lengths_.begin()) - 1;
  return std::min(index, path_lengths_.size() - 2);
}

RouteProjection RouteDeviation::projectPointOntoRouteWithinWindow(double x, double y, double window_start_distance, double window_end_distance) const
{
  RouteProjection best_route_projection;
  if (isPathEmpty() || window_end_distance < 0.0 || window_start_distance > pathLength() || window_start_distance > window_end_distance)
  {
    return best_route_projection;
  }
  const size_t first_segment = segmentAt(std::max(0.0, window_start_distance));
  const size_t last_segment = segmentAt(std::min(pathLength(), window_end_distance));
  const size_t final_route_segment = path_lengths_.size() - 2;
  double best_distance = std::numeric_limits<double>::infinity();
  for (size_t i = first_segment; i <= last_segment; ++i)
  {
    const double segment_start_x = path_[i].x;
    const double segment_start_y = path_[i].y;
    const double dx = path_[i + 1].x - segment_start_x;
    const double dy = path_[i + 1].y - segment_start_y;
    const double length_sq = dx * dx + dy * dy;
    const double raw_fraction = ((x - segment_start_x) * dx + (y - segment_start_y) * dy) / length_sq;
    const double fraction = std::clamp(raw_fraction, i == 0 ? -std::numeric_limits<double>::infinity() : 0.0,
                                       i == final_route_segment ? std::numeric_limits<double>::infinity() : 1.0);
    const double closest_x = segment_start_x + fraction * dx;
    const double closest_y = segment_start_y + fraction * dy;
    const double distance = std::hypot(x - closest_x, y - closest_y);
    if (distance < best_distance)
    {
      best_distance = distance;
      best_route_projection.valid = true;
      best_route_projection.distance_along_route = std::clamp(path_lengths_[i] + fraction * (path_lengths_[i + 1] - path_lengths_[i]), 0.0, pathLength());
      best_route_projection.distance = distance;
      best_route_projection.lateral = std::copysign(distance, dx * (y - segment_start_y) - dy * (x - segment_start_x));
    }
  }
  return best_route_projection;
}

double RouteDeviation::cost(double distance) const
{
  const double abs_distance = std::abs(distance);
  if (abs_distance <= params_.filter_dist)
  {
    const double ratio = abs_distance / params_.filter_dist;
    return ratio * ratio;
  }
  const double remaining = std::max(1e-3, params_.max_route_deviation - abs_distance);
  return 1.0 + (abs_distance - params_.filter_dist) / remaining;
}

visualization_msgs::msg::MarkerArray RouteDeviation::markers(const std::string& frame,
                                                             const builtin_interfaces::msg::Time& stamp) const
{
  visualization_msgs::msg::MarkerArray array;
  Marker clear;
  clear.action = Marker::DELETEALL;
  array.markers.push_back(clear);
  if (isPathEmpty())
  {
    return array;
  }

  const auto preferred = ColorRGBA().set__r(0.2f).set__g(0.8f).set__b(0.4f).set__a(0.6f);
  const auto outer = ColorRGBA().set__r(0.9f).set__g(0.2f).set__b(0.2f).set__a(0.6f);
  array.markers.push_back(offsetLine(frame, stamp, 0, path_, params_.filter_dist, preferred));
  array.markers.push_back(offsetLine(frame, stamp, 1, path_, -params_.filter_dist, preferred));
  array.markers.push_back(offsetLine(frame, stamp, 2, path_, params_.max_route_deviation, outer));
  array.markers.push_back(offsetLine(frame, stamp, 3, path_, -params_.max_route_deviation, outer));

  return array;
}

RouteTrack::RouteTrack(const RouteDeviation& route, const RouteProjection& start, double start_x, double start_y)
  : route_(route), distance_along_route_(start.distance_along_route), previous_x_(start_x), previous_y_(start_y)
{
}

bool RouteTrack::add(double x, double y)
{
  const double step = std::hypot(x - previous_x_, y - previous_y_);
  const double margin = route_.params().projection_margin;
  const RouteProjection projection = route_.projectPointOntoRouteWithinWindow(x, y, distance_along_route_ - margin, distance_along_route_ + step + margin);
  if (!projection.valid || projection.distance > route_.params().max_route_deviation)
  {
    return false;
  }
  distance_along_route_ = projection.distance_along_route;
  previous_x_ = x;
  previous_y_ = y;
  cost_sum_ += route_.cost(projection.distance);
  max_distance_ = std::max(max_distance_, projection.distance);
  ++count_;
  return true;
}

double RouteTrack::meanCost() const
{
  return count_ == 0 ? 0.0 : cost_sum_ / static_cast<double>(count_);
}

}  // namespace route_deviation_critics
