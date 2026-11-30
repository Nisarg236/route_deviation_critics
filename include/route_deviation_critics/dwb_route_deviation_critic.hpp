#pragma once

#include <dwb_core/trajectory_critic.hpp>
#include <nav2_ros_common/publisher.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "route_deviation_critics/route_deviation.hpp"

namespace route_deviation_critics
{
/**
 * @brief Scores how far a trajectory strays sideways from the plan and rejects it beyond max_route_deviation.
 *
 * Each pose is projected near the previous pose's progress along the plan, so a trajectory never snaps to an unrelated
 * part of a plan that loops back. The score is the mean of RouteDeviation::cost over the poses.
 *
 * Parameters under <dwb>.<critic>: filter_dist, max_route_deviation, route_start_window, projection_margin and
 * publish_markers. filter_dist and max_route_deviation are re-read every cycle, so they can change at runtime. Markers
 * go to <dwb>/<critic>/route_deviation.
 */
class RouteDeviationCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override;
  bool prepare(const geometry_msgs::msg::Pose& pose, const nav_2d_msgs::msg::Twist2D& vel,
               const geometry_msgs::msg::Pose& goal, const nav_msgs::msg::Path& global_plan) override;
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D& traj) override;

  const RouteDeviation& route() const
  {
    return route_;
  }

  void setParams(const RouteDeviationParams& params)
  {
    route_ = RouteDeviation(params);
  }

private:
  void updateBands();

  RouteDeviation route_;
  RouteProjection robot_;
  double robot_x_{ 0.0 };
  double robot_y_{ 0.0 };
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace route_deviation_critics
