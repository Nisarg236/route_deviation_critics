#pragma once

#include <nav2_mppi_controller/critic_function.hpp>
#include <nav2_ros_common/publisher.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "route_deviation_critics/route_deviation.hpp"

namespace route_deviation_critics
{
/**
 * @brief MPPI critic scoring how far each sampled trajectory strays sideways from the path.
 *
 * Adds cost_weight * (mean RouteDeviation::cost)^cost_power per trajectory, and rejection_cost to one that leaves the
 * outer corridor. Parameters under <controller>.<critic>: filter_dist, max_route_deviation, route_start_window,
 * projection_margin, cost_weight, cost_power, rejection_cost and publish_markers. Markers go to
 * <controller>/<critic>/route_deviation.
 */
class MPPIRouteDeviationCritic : public mppi::critics::CriticFunction
{
public:
  void initialize() override;
  void score(mppi::CriticData& data) override;

private:
  RouteDeviationParams params_;
  RouteDeviation route_;
  float weight_{ 5.0f };
  int power_{ 1 };
  float rejection_cost_{ 1000.0f };
  bool publish_markers_{ true };
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace route_deviation_critics
