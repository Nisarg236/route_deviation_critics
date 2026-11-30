#include "route_deviation_critics/dwb_route_deviation_critic.hpp"

#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include <dwb_core/exceptions.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace route_deviation_critics
{
namespace
{
rcl_interfaces::msg::ParameterDescriptor rangeDescriptor(const std::string& description, double from, double to)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = from;
  range.to_value = to;
  descriptor.floating_point_range.push_back(range);
  return descriptor;
}
}  // namespace

void RouteDeviationCritic::onInit()
{
  auto node = node_.lock();
  if (!node)
  {
    throw std::runtime_error("RouteDeviationCritic: unable to lock the node");
  }
  const std::string prefix = dwb_plugin_name_ + "." + name_ + ".";
  RouteDeviationParams params;
  params.filter_dist = node->declare_or_get_parameter(
      prefix + "filter_dist", params.filter_dist, rangeDescriptor("Inner band half-width [m]", 0.05, 1.5));
  params.max_route_deviation = node->declare_or_get_parameter(
      prefix + "max_route_deviation", params.max_route_deviation, rangeDescriptor("Outer band half-width [m]", 0.1, 2.0));
  params.route_start_window = node->declare_or_get_parameter(prefix + "route_start_window", params.route_start_window);
  params.projection_margin = node->declare_or_get_parameter(prefix + "projection_margin", params.projection_margin);
  route_ = RouteDeviation(params);

  if (node->declare_or_get_parameter(prefix + "publish_markers", true))
  {
    // Wrapped controllers name DWB "<controller>.<inner>", and topic names cannot contain dots.
    std::string topic_ns = dwb_plugin_name_;
    std::replace(topic_ns.begin(), topic_ns.end(), '.', '/');
    markers_pub_ =
        node->create_publisher<visualization_msgs::msg::MarkerArray>(topic_ns + "/" + name_ + "/route_deviation");
    // DWB has no critic lifecycle, so the publisher is active from the start.
    markers_pub_->on_activate();
  }
}

void RouteDeviationCritic::updateBands()
{
  auto node = node_.lock();
  if (!node)
  {
    return;
  }
  const std::string prefix = dwb_plugin_name_ + "." + name_ + ".";
  RouteDeviationParams params = route_.params();
  params.filter_dist = node->get_parameter(prefix + "filter_dist").as_double();
  params.max_route_deviation = node->get_parameter(prefix + "max_route_deviation").as_double();
  route_ = RouteDeviation(params);
}

bool RouteDeviationCritic::prepare(const geometry_msgs::msg::Pose& pose, const nav_2d_msgs::msg::Twist2D&,
                                   const geometry_msgs::msg::Pose&, const nav_msgs::msg::Path& global_plan)
{
  updateBands();
  std::vector<geometry_msgs::msg::Point> path;
  path.reserve(global_plan.poses.size());
  for (const auto& plan_pose : global_plan.poses)
  {
    path.push_back(plan_pose.pose.position);
  }
  route_.setRoute(path);
  robot_x_ = pose.position.x;
  robot_y_ = pose.position.y;
  robot_ = route_.projectRobot(robot_x_, robot_y_);

  if (markers_pub_)
  {
    auto node = node_.lock();
    if (node && markers_pub_->get_subscription_count() > 0)
    {
      markers_pub_->publish(route_.markers(global_plan.header.frame_id, node->now()));
    }
  }
  return robot_.valid;
}

double RouteDeviationCritic::scoreTrajectory(const dwb_msgs::msg::Trajectory2D& traj)
{
  if (!robot_.valid)
  {
    return 0.0;
  }
  RouteTrack track(route_, robot_, robot_x_, robot_y_);
  for (const auto& pose : traj.poses)
  {
    if (!track.add(pose.position.x, pose.position.y))
    {
      char description[96];
      std::snprintf(description, sizeof(description), "Trajectory leaves the route by more than %.2f m",
                    route_.params().max_route_deviation);
      throw dwb_core::IllegalTrajectoryException(name_, description);
    }
  }
  return track.meanCost();
}

}  // namespace route_deviation_critics

PLUGINLIB_EXPORT_CLASS(route_deviation_critics::RouteDeviationCritic, dwb_core::TrajectoryCritic)
