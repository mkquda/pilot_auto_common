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

#include "autoware/boundary_departure_checker/detail/boundary_height.hpp"

#include <gtest/gtest.h>
#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>

#include <limits>
#include <string>

namespace autoware::boundary_departure_checker::boundary_height
{
namespace
{
constexpr double k_height_threshold_m = 1.54;

lanelet::LineString3d make_line(
  const double x0, const double y0, const double z0, const double x1, const double y1,
  const double z1)
{
  lanelet::Point3d p0(lanelet::utils::getId(), x0, y0, z0);
  lanelet::Point3d p1(lanelet::utils::getId(), x1, y1, z1);
  return lanelet::LineString3d(lanelet::utils::getId(), {p0, p1});
}

void add_road_lanelet(
  lanelet::LaneletMap & map, const double y_center, const double z0, const double z1,
  const std::string & subtype)
{
  auto left = make_line(-50.0, y_center + 1.5, z0, 50.0, y_center + 1.5, z1);
  auto right = make_line(-50.0, y_center - 1.5, z0, 50.0, y_center - 1.5, z1);
  auto centerline = make_line(-50.0, y_center, z0, 50.0, y_center, z1);
  lanelet::Lanelet lanelet(lanelet::utils::getId(), left, right);
  lanelet.setCenterline(centerline);
  if (!subtype.empty()) {
    lanelet.attributes()[lanelet::AttributeName::Subtype] = subtype;
  }
  map.add(lanelet);
}

void add_road_lanelet(
  lanelet::LaneletMap & map, const double y_center, const double z, const std::string & subtype)
{
  add_road_lanelet(map, y_center, z, z, subtype);
}

Segment3d make_segment(const double y, const double z)
{
  return {{0.0, y, z}, {10.0, y, z}};
}

Segment3d make_segment(const double y, const double z0, const double z1)
{
  return {{0.0, y, z0}, {10.0, y, z1}};
}
}  // namespace

TEST(BoundaryHeightTest, CurbAtRoadHeightIsLow)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, SlopedCenterlineUsesInterpolatedRoadZ)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, 2.0, "road");
  const auto segment = make_segment(1.5, 1.1, 1.3);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 1.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 1.2, 1e-6);
}

TEST(BoundaryHeightTest, NonFiniteSegmentIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, std::numeric_limits<double>::quiet_NaN());

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, FourMeterWallKeepsRoadAndIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 4.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, GuardRailBelowThresholdIsLow)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 0.8);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
}

TEST(BoundaryHeightTest, HeightAtThresholdIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, k_height_threshold_m);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, BorderSlightlyBelowRoadIsLow)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, -0.2);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, FiveMeterWallKeepsRoadAndIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, k_max_encoded_boundary_height_m);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, WallAboveFiveMetersLosesRoad)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, k_max_encoded_boundary_height_m + 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, OneHighEndMakesSegmentHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 0.1, 2.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, SegmentWithoutRoadIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(20.0, 0.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, UpperCurbOnStackedRoadsFailsLookup)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 0.0, 4.0, "road");
  const auto segment = make_segment(1.5, 4.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, EndsOnDifferentLevelsStayLowWhenBothEndsAreLow)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 20.0, 4.0, "road");
  const Segment3d segment{{0.0, 1.5, 0.1}, {10.0, 18.5, 4.1}};

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 4.0, 1e-6);
}

TEST(BoundaryHeightTest, LongLowSegmentOnSlopedRoadStaysLow)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, 10.0, "road");
  const Segment3d segment{{-20.0, 1.5, 3.1}, {20.0, 1.5, 7.1}};

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 3.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 7.0, 1e-6);
}

TEST(BoundaryHeightTest, EndsOnDifferentLevelsAreHighWhenOneEndIsHigh)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 20.0, 4.0, "road");
  const Segment3d segment{{0.0, 1.5, 0.1}, {10.0, 18.5, 4.0 + k_height_threshold_m}};

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 4.0, 1e-6);
}

TEST(BoundaryHeightTest, FourMeterWallDoesNotTakeTheUpperRoad)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 0.0, 5.0, "road");
  const auto segment = make_segment(1.5, 4.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
}

TEST(BoundaryHeightTest, StackedRoadsUseTheClearlyCloserLevel)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 6.0, 5.0, "road");
  const auto segment = make_segment(1.5, 4.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, SimilarlyCloseStackedLevelsFail)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 4.0, 5.0, "road");
  const auto segment = make_segment(1.5, 4.0);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, ZeroThresholdKeepsRoadZAndUsesHighClass)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 0.1);

  const auto result = classify_segment(map, segment, 0.0);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, LaneletWithoutRoadSubtypeIsIgnored)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "");
  const auto segment = make_segment(1.5, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
}

TEST(BoundaryHeightTest, ShoulderLaneletIsAccepted)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road_shoulder");
  const auto segment = make_segment(1.5, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
}

TEST(BoundaryHeightTest, UpperCurbAboveLowerLaneCenterUsesUpperRoad)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  add_road_lanelet(map, 1.5, 4.0, "road");
  const auto segment = make_segment(0.0, 4.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  ASSERT_TRUE(result.end_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 4.0, 1e-6);
  EXPECT_NEAR(*result.end_road_z, 4.0, 1e-6);
}

TEST(BoundaryHeightTest, QueryOnLaneBoundStillMatches)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, QueryJustInsideLaneletStillMatches)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5 - 0.5 * k_boundary_inside_lanelet_tolerance_m, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(result.start_road_z.has_value());
  EXPECT_NEAR(*result.start_road_z, 0.0, 1e-6);
}

TEST(BoundaryHeightTest, QueryWellInsideLaneletDoesNotMatch)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  const auto segment = make_segment(1.5 - k_boundary_inside_lanelet_tolerance_m - 0.1, 0.1);

  const auto result = classify_segment(map, segment, k_height_threshold_m);

  EXPECT_EQ(result.height_class, BoundaryHeightClass::HIGH);
  EXPECT_FALSE(result.start_road_z.has_value());
  EXPECT_FALSE(result.end_road_z.has_value());
}

TEST(BoundaryHeightTest, SharedEndpointCacheClassifiesAdjacentSegments)
{
  lanelet::LaneletMap map;
  add_road_lanelet(map, 0.0, 0.0, "road");
  RoadUnderPointCache cache(map);
  const Segment3d first{{0.0, 1.5, 0.1}, {10.0, 1.5, 0.1}};
  const Segment3d second{{10.0, 1.5, 0.1}, {20.0, 1.5, 0.1}};

  const auto first_result = classify_segment(cache, first, k_height_threshold_m);
  const auto second_result = classify_segment(cache, second, k_height_threshold_m);

  EXPECT_EQ(first_result.height_class, BoundaryHeightClass::LOW);
  EXPECT_EQ(second_result.height_class, BoundaryHeightClass::LOW);
  ASSERT_TRUE(first_result.end_road_z.has_value());
  ASSERT_TRUE(second_result.start_road_z.has_value());
  EXPECT_NEAR(*first_result.end_road_z, *second_result.start_road_z, 1e-6);
}
}  // namespace autoware::boundary_departure_checker::boundary_height
