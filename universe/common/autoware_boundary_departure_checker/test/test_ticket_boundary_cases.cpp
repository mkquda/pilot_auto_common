// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/boundary_departure_checker/uncrossable_boundary_checker.hpp"

#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>

#include <cmath>
#include <memory>
#include <vector>

namespace autoware::boundary_departure_checker
{
namespace
{
constexpr double k_height_threshold_m = 1.54;
constexpr double k_left_offset_m = -0.1;
constexpr double k_traj_y = -1.5;
constexpr double k_curb_y = 1.815;
constexpr double k_wall_y = 1.825;

autoware::vehicle_info_utils::VehicleInfo create_vehicle_info()
{
  return autoware::vehicle_info_utils::createVehicleInfo(
    0.383, 0.235, 2.79, 1.64, 1.0, 1.1, 2.5, 0.128, 0.128, 0.70);
}

UncrossableBoundaryDepartureParam create_param()
{
  UncrossableBoundaryDepartureParam param;
  param.critical_departure_lateral_th_m = 0.01;
  param.on_time_buffer_s = 0.15;
  param.off_time_buffer_s = 0.15;
  param.time_to_departure_cutoff_s = 3.0;
  param.boundary_types_to_detect = {"road_border"};
  param.low_boundary.height_threshold_m = k_height_threshold_m;
  param.low_boundary.footprint_offset.left_m = k_left_offset_m;
  return param;
}

lanelet::LineString3d make_border(
  const double y, const double z, const std::vector<double> & xs = {-100.0, 100.0})
{
  std::vector<lanelet::Point3d> points;
  points.reserve(xs.size());
  for (const auto x : xs) {
    points.emplace_back(lanelet::utils::getId(), x, y, z);
  }
  lanelet::LineString3d border(lanelet::utils::getId(), points);
  border.attributes()[lanelet::AttributeName::Type] = "road_border";
  return border;
}

void add_road(lanelet::LaneletMap & map, const double left_y, const double right_y, const double z)
{
  lanelet::Point3d left0(lanelet::utils::getId(), -100.0, left_y, z);
  lanelet::Point3d left1(lanelet::utils::getId(), 100.0, left_y, z);
  lanelet::Point3d right0(lanelet::utils::getId(), -100.0, right_y, z);
  lanelet::Point3d right1(lanelet::utils::getId(), 100.0, right_y, z);
  lanelet::LineString3d left(lanelet::utils::getId(), {left0, left1});
  lanelet::LineString3d right(lanelet::utils::getId(), {right0, right1});
  lanelet::Lanelet road(lanelet::utils::getId(), left, right);
  road.attributes()[lanelet::AttributeName::Subtype] = "road";
  map.add(road);
}

TrajectoryPoints create_stopped_trajectory(const double z)
{
  TrajectoryPoints traj;
  for (int i = 0; i < 5; ++i) {
    TrajectoryPoint point;
    point.pose.position.x = 0.0;
    point.pose.position.y = k_traj_y;
    point.pose.position.z = z;
    point.pose.orientation = autoware_utils_geometry::create_quaternion_from_yaw(0.0);
    const double time = i * 0.5;
    point.time_from_start.sec = static_cast<int32_t>(time);
    point.time_from_start.nanosec = static_cast<uint32_t>((time - point.time_from_start.sec) * 1e9);
    point.longitudinal_velocity_mps = 0.0F;
    traj.push_back(point);
  }
  return traj;
}

EgoDynamicState create_ego_state(const TrajectoryPoints & traj)
{
  EgoDynamicState state;
  state.pose_with_cov.pose = traj.front().pose;
  for (auto & covariance : state.pose_with_cov.covariance) {
    covariance = 0.0;
  }
  state.velocity = 0.0;
  state.acceleration = 0.0;
  state.current_time_s = 0.0;
  return state;
}

DepartureResult evaluate_map(const lanelet::LaneletMapPtr & map, const double traj_z = 0.0)
{
  UncrossableBoundaryChecker checker(map, create_param(), create_vehicle_info());
  const auto traj = create_stopped_trajectory(traj_z);
  HysteresisState state;
  return checker.update_departure_status(traj, create_ego_state(traj), state);
}

lanelet::LaneletMapPtr make_curb_and_wall_map(const double wall_z, const bool dense_curb)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  if (dense_curb) {
    // The nearest-segment query uses the front of the left side, near x = 3.79.
    std::vector<double> xs;
    for (int i = 0; i <= 6; ++i) {
      xs.push_back(2.8 + 0.3 * static_cast<double>(i));
    }
    map->add(make_border(k_curb_y, 0.0, xs));
  } else {
    map->add(make_border(k_curb_y, 0.0));
  }
  map->add(make_border(k_wall_y, wall_z));
  add_road(*map, 2.0, -2.0, 0.0);
  return map;
}
}  // namespace

TEST(TicketBoundaryCasesTest, TwoMeterWallBehindCurbIsCritical)
{
  // The curb is inside the full footprint and outside the shrunk footprint. The wall is high, so
  // the full footprint still overlaps it.
  const auto result = evaluate_map(make_curb_and_wall_map(2.0, false));
  EXPECT_EQ(result.status, DepartureType::CRITICAL);
}

TEST(TicketBoundaryCasesTest, FourMeterWallBehindCurbIsCritical)
{
  const auto result = evaluate_map(make_curb_and_wall_map(4.0, false));
  EXPECT_EQ(result.status, DepartureType::CRITICAL);
}

TEST(TicketBoundaryCasesTest, GuardRailBelowThresholdUsesShrunkFootprint)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  map->add(make_border(2.0, 0.8));
  add_road(*map, 2.0, -2.0, 0.0);

  const auto result = evaluate_map(map);

  // Full left side is at Y = 1.82. The -0.1 m offset moves it to Y = 1.72, so the distance is
  // 2.0 - 1.72 = 0.28.
  EXPECT_NEAR(result.lat_dist_to_uncrossable_bound, 0.28, 1e-6);
  EXPECT_NE(result.status, DepartureType::CRITICAL);
}

TEST(TicketBoundaryCasesTest, BridgeBorderAboveEgoIsSkipped)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  map->add(make_border(k_wall_y, 6.0));
  add_road(*map, 2.0, -2.0, 6.0);

  const auto result = evaluate_map(map, 0.0);

  EXPECT_NE(result.status, DepartureType::CRITICAL);
  EXPECT_FALSE(std::isfinite(result.lat_dist_to_uncrossable_bound));
}

TEST(TicketBoundaryCasesTest, RampOverItselfKeepsTheWallOnTheEgoLevel)
{
  auto both_walls = std::make_shared<lanelet::LaneletMap>();
  both_walls->add(make_border(k_wall_y, 2.0));
  both_walls->add(make_border(k_wall_y, 8.0));
  add_road(*both_walls, 2.0, -2.0, 0.0);
  add_road(*both_walls, 2.0, -2.0, 6.0);

  EXPECT_EQ(evaluate_map(both_walls, 0.0).status, DepartureType::CRITICAL);
  EXPECT_EQ(evaluate_map(both_walls, 6.0).status, DepartureType::CRITICAL);

  auto upper_wall_only = std::make_shared<lanelet::LaneletMap>();
  upper_wall_only->add(make_border(k_wall_y, 8.0));
  add_road(*upper_wall_only, 2.0, -2.0, 0.0);
  add_road(*upper_wall_only, 2.0, -2.0, 6.0);
  EXPECT_NE(evaluate_map(upper_wall_only, 0.0).status, DepartureType::CRITICAL);

  auto lower_wall_only = std::make_shared<lanelet::LaneletMap>();
  lower_wall_only->add(make_border(k_wall_y, 2.0));
  add_road(*lower_wall_only, 2.0, -2.0, 0.0);
  add_road(*lower_wall_only, 2.0, -2.0, 6.0);
  EXPECT_NE(evaluate_map(lower_wall_only, 6.0).status, DepartureType::CRITICAL);
}

TEST(TicketBoundaryCasesTest, DenseCurbDoesNotHideTheWallBehindIt)
{
  const auto result = evaluate_map(make_curb_and_wall_map(2.0, true));
  EXPECT_EQ(result.status, DepartureType::CRITICAL);
}

TEST(TicketBoundaryCasesTest, SegmentWithNoRoadWithinTenMetersUsesFullFootprint)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  map->add(make_border(2.0, 0.0));

  const auto result = evaluate_map(map);

  // The failed lookup puts the segment in the high tree, so the distance is 2.0 - 1.82 = 0.18.
  EXPECT_NEAR(result.lat_dist_to_uncrossable_bound, 0.18, 1e-6);
}
}  // namespace autoware::boundary_departure_checker
