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

#include "autoware/boundary_departure_checker/detail/boundary_departure_evaluator.hpp"
#include "autoware/boundary_departure_checker/detail/type_alias.hpp"
#include "autoware/boundary_departure_checker/parameters.hpp"

#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>

#include <memory>

namespace autoware::boundary_departure_checker
{
namespace
{
constexpr double k_height_threshold_m = 0.05;

autoware::vehicle_info_utils::VehicleInfo create_vehicle_info()
{
  return autoware::vehicle_info_utils::createVehicleInfo(
    0.383, 0.235, 2.79, 1.64, 1.0, 1.1, 2.5, 0.128, 0.128, 0.70);
}

UncrossableBoundaryDepartureParam create_param(const double height_threshold_m)
{
  UncrossableBoundaryDepartureParam param;
  param.boundary_types_to_detect = {"road_border"};
  param.low_boundary.height_threshold_m = height_threshold_m;
  return param;
}

void add_road_border(lanelet::LaneletMap & map, const double border_z)
{
  lanelet::Point3d p1(lanelet::utils::getId(), -100.0, 2.0, border_z);
  lanelet::Point3d p2(lanelet::utils::getId(), 100.0, 2.0, border_z);
  lanelet::LineString3d border(lanelet::utils::getId(), {p1, p2});
  border.attributes()[lanelet::AttributeName::Type] = "road_border";
  map.add(border);
}

void add_road_lanelet(lanelet::LaneletMap & map)
{
  lanelet::Point3d left0(lanelet::utils::getId(), -100.0, 2.0, 0.0);
  lanelet::Point3d left1(lanelet::utils::getId(), 100.0, 2.0, 0.0);
  lanelet::Point3d right0(lanelet::utils::getId(), -100.0, -2.0, 0.0);
  lanelet::Point3d right1(lanelet::utils::getId(), 100.0, -2.0, 0.0);
  lanelet::LineString3d left(lanelet::utils::getId(), {left0, left1});
  lanelet::LineString3d right(lanelet::utils::getId(), {right0, right1});
  lanelet::Lanelet road(lanelet::utils::getId(), left, right);
  road.attributes()[lanelet::AttributeName::Subtype] = "road";
  map.add(road);
}

BoundaryDepartureEvaluator create_evaluator(
  const lanelet::LaneletMapPtr & map, const double height_threshold_m)
{
  return {map, create_param(height_threshold_m), create_vehicle_info()};
}
}  // namespace

TEST(BoundarySplitTest, CurbWithRoadEntersLowTree)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  add_road_border(*map, 0.0);
  add_road_lanelet(*map);

  const auto evaluator = create_evaluator(map, k_height_threshold_m);

  EXPECT_FALSE(evaluator.low_rtree().empty());
  EXPECT_TRUE(evaluator.high_rtree().empty());
}

TEST(BoundarySplitTest, WallWithRoadEntersHighTree)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  add_road_border(*map, 4.0);
  add_road_lanelet(*map);

  const auto evaluator = create_evaluator(map, k_height_threshold_m);

  EXPECT_TRUE(evaluator.low_rtree().empty());
  EXPECT_FALSE(evaluator.high_rtree().empty());
}

TEST(BoundarySplitTest, FailedLookupEntersHighTree)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  add_road_border(*map, 0.0);

  const auto evaluator = create_evaluator(map, k_height_threshold_m);

  EXPECT_TRUE(evaluator.low_rtree().empty());
  EXPECT_FALSE(evaluator.high_rtree().empty());
}

TEST(BoundarySplitTest, ZeroThresholdEntersHighTree)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  add_road_border(*map, 0.0);
  add_road_lanelet(*map);

  const auto evaluator = create_evaluator(map, 0.0);

  EXPECT_TRUE(evaluator.low_rtree().empty());
  EXPECT_FALSE(evaluator.high_rtree().empty());
}

TEST(BoundarySplitTest, IndexedSegmentKeepsRoadZ)
{
  auto map = std::make_shared<lanelet::LaneletMap>();
  add_road_border(*map, 0.0);
  add_road_lanelet(*map);

  const auto evaluator = create_evaluator(map, k_height_threshold_m);
  const auto results = evaluator.low_rtree().query(Point2d{0.0, 2.0}, 1);

  ASSERT_EQ(results.size(), 1U);
  ASSERT_TRUE(results.front().second.start_road_z.has_value());
  ASSERT_TRUE(results.front().second.end_road_z.has_value());
  EXPECT_NEAR(*results.front().second.start_road_z, 0.0, 1e-6);
  EXPECT_NEAR(*results.front().second.end_road_z, 0.0, 1e-6);
}
}  // namespace autoware::boundary_departure_checker
