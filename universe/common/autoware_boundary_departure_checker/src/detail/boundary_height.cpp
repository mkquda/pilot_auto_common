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

#include <autoware/lanelet2_utils/kind.hpp>

#include <lanelet2_core/geometry/BoundingBox.h>
#include <lanelet2_core/geometry/LineString.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace autoware::boundary_departure_checker::boundary_height
{
namespace
{
struct ClosestCenterlinePoint
{
  double xy_distance_m{std::numeric_limits<double>::infinity()};
  double z{0.0};
};

bool is_finite_xy(const double x, const double y)
{
  return std::isfinite(x) && std::isfinite(y);
}

bool is_finite_point(const autoware_utils_geometry::Point3d & point)
{
  return is_finite_xy(point.x(), point.y()) && std::isfinite(point.z());
}

Point2d to_point_2d(const autoware_utils_geometry::Point3d & point)
{
  return {point.x(), point.y()};
}

bool is_road_or_shoulder(const lanelet::ConstLanelet & lanelet)
{
  return autoware::experimental::lanelet2_utils::is_road_lane(lanelet) ||
         autoware::experimental::lanelet2_utils::is_shoulder_lane(lanelet);
}

std::optional<ClosestCenterlinePoint> closest_centerline_point(
  const lanelet::ConstLineString3d & centerline, const Point2d & query)
{
  if (centerline.empty() || !is_finite_xy(query.x(), query.y())) {
    return std::nullopt;
  }

  const auto & points = centerline.basicLineString();
  if (points.size() == 1) {
    const auto & point = points.front();
    if (!is_finite_xy(point.x(), point.y()) || !std::isfinite(point.z())) {
      return std::nullopt;
    }
    const Point2d centerline_point{point.x(), point.y()};
    return ClosestCenterlinePoint{boost::geometry::distance(query, centerline_point), point.z()};
  }

  ClosestCenterlinePoint closest;
  bool found = false;
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    const auto & start_pt = points[i];
    const auto & end_pt = points[i + 1];
    if (
      !is_finite_xy(start_pt.x(), start_pt.y()) || !std::isfinite(start_pt.z()) ||
      !is_finite_xy(end_pt.x(), end_pt.y()) || !std::isfinite(end_pt.z())) {
      continue;
    }

    const Point2d start{start_pt.x(), start_pt.y()};
    const Point2d end{end_pt.x(), end_pt.y()};
    const Point2d direction{end.x() - start.x(), end.y() - start.y()};
    const Point2d start_to_query{query.x() - start.x(), query.y() - start.y()};
    const double query_dot_direction = boost::geometry::dot_product(start_to_query, direction);
    const double squared_length = boost::geometry::dot_product(direction, direction);
    const double ratio =
      squared_length > 0.0 ? std::clamp(query_dot_direction / squared_length, 0.0, 1.0) : 0.0;
    const Point2d projected{start.x() + ratio * direction.x(), start.y() + ratio * direction.y()};
    const double xy_distance_m = boost::geometry::distance(query, projected);
    if (!std::isfinite(xy_distance_m)) {
      continue;
    }
    if (!found || xy_distance_m < closest.xy_distance_m) {
      closest.xy_distance_m = xy_distance_m;
      closest.z = start_pt.z() + ratio * (end_pt.z() - start_pt.z());
      found = true;
    }
  }

  if (!found || !std::isfinite(closest.z)) {
    return std::nullopt;
  }
  return closest;
}

bool is_nearer_in_xy(const RoadUnderPoint & lhs, const RoadUnderPoint & rhs)
{
  return lhs.xy_distance_m < rhs.xy_distance_m;
}

RoadUnderPoint nearest_road_in_xy(const std::vector<RoadUnderPoint> & roads)
{
  return *std::min_element(roads.begin(), roads.end(), is_nearer_in_xy);
}

std::vector<std::vector<RoadUnderPoint>> group_roads_by_level(
  std::vector<RoadUnderPoint> candidates)
{
  std::sort(
    candidates.begin(), candidates.end(),
    [](const RoadUnderPoint & lhs, const RoadUnderPoint & rhs) { return lhs.road_z < rhs.road_z; });

  std::vector<std::vector<RoadUnderPoint>> groups;
  for (const auto & candidate : candidates) {
    if (
      groups.empty() ||
      candidate.road_z - groups.back().front().road_z > k_road_level_separation_m) {
      groups.push_back({candidate});
    } else {
      groups.back().push_back(candidate);
    }
  }
  return groups;
}

std::optional<RoadUnderPoint> select_road_by_level(const std::vector<RoadUnderPoint> & candidates)
{
  if (candidates.empty()) {
    return std::nullopt;
  }

  const auto groups = group_roads_by_level(candidates);
  if (groups.size() == 1) {
    return nearest_road_in_xy(groups.front());
  }

  std::vector<RoadUnderPoint> nearest_per_group;
  nearest_per_group.reserve(groups.size());
  for (const auto & group : groups) {
    nearest_per_group.push_back(nearest_road_in_xy(group));
  }

  const auto closest_it =
    std::min_element(nearest_per_group.begin(), nearest_per_group.end(), is_nearer_in_xy);
  for (auto it = nearest_per_group.begin(); it != nearest_per_group.end(); ++it) {
    if (it == closest_it) {
      continue;
    }
    if (it->xy_distance_m - closest_it->xy_distance_m < k_road_level_xy_gap_m) {
      return std::nullopt;
    }
  }
  return *closest_it;
}
}  // namespace

std::optional<RoadUnderPoint> find_road_under_point(
  const lanelet::LaneletMap & lanelet_map, const autoware_utils_geometry::Point3d & query,
  const double association_radius_m)
{
  if (
    !is_finite_point(query) || !std::isfinite(association_radius_m) || association_radius_m < 0.0) {
    return std::nullopt;
  }

  const lanelet::BoundingBox2d box{
    lanelet::BasicPoint2d{query.x() - association_radius_m, query.y() - association_radius_m},
    lanelet::BasicPoint2d{query.x() + association_radius_m, query.y() + association_radius_m}};

  std::vector<RoadUnderPoint> candidates;
  for (const auto & lanelet : lanelet_map.laneletLayer.search(box)) {
    if (!is_road_or_shoulder(lanelet)) {
      continue;
    }

    const auto closest = closest_centerline_point(lanelet.centerline(), to_point_2d(query));
    if (!closest || closest->xy_distance_m > association_radius_m) {
      continue;
    }
    if (
      closest->z > query.z() + k_boundary_below_road_tolerance_m ||
      query.z() - closest->z > k_max_encoded_boundary_height_m) {
      continue;
    }
    const auto query_2d = lanelet::BasicPoint2d{query.x(), query.y()};
    const double left_m = lanelet::geometry::signedDistance(lanelet.leftBound2d(), query_2d);
    const double right_m = lanelet::geometry::signedDistance(lanelet.rightBound2d(), query_2d);
    if (
      left_m < -k_boundary_inside_lanelet_tolerance_m &&
      right_m > k_boundary_inside_lanelet_tolerance_m) {
      continue;
    }
    candidates.push_back(RoadUnderPoint{lanelet, closest->xy_distance_m, closest->z});
  }

  return select_road_by_level(candidates);
}

std::optional<RoadUnderSegment> find_road_under_segment(
  const lanelet::LaneletMap & lanelet_map, const Segment3d & segment,
  const double association_radius_m)
{
  const auto start = find_road_under_point(lanelet_map, segment.first, association_radius_m);
  const auto end = find_road_under_point(lanelet_map, segment.second, association_radius_m);
  if (!start || !end) {
    return std::nullopt;
  }
  return RoadUnderSegment{*start, *end};
}

std::optional<SegmentEndHeights> calc_segment_height(
  const Segment3d & segment, const RoadUnderSegment & road)
{
  if (
    !is_finite_point(segment.first) || !is_finite_point(segment.second) ||
    !std::isfinite(road.start.road_z) || !std::isfinite(road.end.road_z)) {
    return std::nullopt;
  }
  return SegmentEndHeights{
    segment.first.z() - road.start.road_z, segment.second.z() - road.end.road_z};
}

SegmentHeightClassification classify_segment(
  const lanelet::LaneletMap & lanelet_map, const Segment3d & segment,
  const double height_threshold_m)
{
  SegmentHeightClassification result;
  const auto road = find_road_under_segment(lanelet_map, segment);
  if (!road) {
    return result;
  }

  result.start_road_z = road->start.road_z;
  result.end_road_z = road->end.road_z;

  if (!(height_threshold_m > 0.0)) {
    return result;
  }

  const auto heights = calc_segment_height(segment, *road);
  if (!heights) {
    return result;
  }
  if (heights->start_m >= height_threshold_m || heights->end_m >= height_threshold_m) {
    return result;
  }

  result.height_class = BoundaryHeightClass::LOW;
  return result;
}

}  // namespace autoware::boundary_departure_checker::boundary_height
