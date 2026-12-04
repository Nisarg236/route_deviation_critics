#include "route_deviation_critics/mppi_route_deviation_critic.hpp"
#include "geometry_msgs/msg/point.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

namespace route_deviation_critics
{
void MPPIRouteDeviationCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(params_.filter_dist, "filter_dist", params_.filter_dist);
  getParam(params_.max_route_deviation, "max_route_deviation", params_.max_route_deviation);
  getParam(params_.route_start_window, "route_start_window", params_.route_start_window);
  getParam(params_.projection_margin, "projection_margin", params_.projection_margin);
  getParam(weight_, "cost_weight", weight_);
  getParam(power_, "cost_power", power_);
  getParam(rejection_cost_, "rejection_cost", rejection_cost_);
  getParam(publish_markers_, "publish_markers", publish_markers_);

  route_ = RouteDeviation(params_);

  if (publish_markers_)
  {
    auto node = parent_.lock();
    std::string topic = name_;
    std::replace(topic.begin(), topic.end(), '.', '/');
    markers_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(topic + "/route_deviation");
    // MPPI has no critic lifecycle, so the publisher is active from the start.
    markers_pub_->on_activate();
  }
  RCLCPP_INFO(logger_, "RouteDeviationCritic instantiated with %d power and %f weight.", power_, weight_);
}

void MPPIRouteDeviationCritic::score(mppi::CriticData& data)
{
  if (!enabled_)
  {
    return;
  }
  // The parameters handler updates params_ at runtime.
  route_ = RouteDeviation(params_);

  std::vector<geometry_msgs::msg::Point> path(data.path.x.size());
  for (size_t i = 0; i < path.size(); ++i)
  {
    path[i].x = data.path.x(i);
    path[i].y = data.path.y(i);
  }
  route_.setRoute(path);

  const double robot_x = data.state.pose.pose.position.x;
  const double robot_y = data.state.pose.pose.position.y;
  const RouteProjection robot = route_.projectRobot(robot_x, robot_y);

  if (markers_pub_ && markers_pub_->get_subscription_count() > 0)
  {
    markers_pub_->publish(route_.markers(data.state.pose.header.frame_id, data.state.pose.header.stamp));
  }
  if (!robot.valid)
  {
    return;
  }

  const auto& xs_traj = data.trajectories.x;
  const auto& ys_traj = data.trajectories.y;
  const Eigen::Index batch = xs_traj.rows();
  const Eigen::Index steps = xs_traj.cols();
  for (Eigen::Index i = 0; i < batch; ++i)
  {
    RouteTrack track(route_, robot, robot_x, robot_y);
    bool inside = true;
    for (Eigen::Index t = 0; t < steps && inside; ++t)
    {
      inside = track.add(xs_traj(i, t), ys_traj(i, t));
    }
    if (!inside)
    {
      data.costs(i) += rejection_cost_;
      continue;
    }
    data.costs(i) += static_cast<float>(std::pow(weight_ * track.meanCost(), power_));
  }
}

}  // namespace route_deviation_critics

PLUGINLIB_EXPORT_CLASS(route_deviation_critics::MPPIRouteDeviationCritic, mppi::critics::CriticFunction)
