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

#ifndef AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__BOUNDARY_HEIGHT_HPP_
#define AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__BOUNDARY_HEIGHT_HPP_

#include "autoware/boundary_departure_checker/detail/type_alias.hpp"

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_core/primitives/LineString.h>

#include <cstdint>
#include <optional>
#include <unordered_map>

namespace autoware::boundary_departure_checker::boundary_height
{
constexpr double k_road_association_radius_m{10.0};  ///< maximum XY distance from a query point to
                                                     ///< its road [m]
constexpr double k_road_level_separation_m{2.0};     ///< road z gap that counts as two levels [m]
constexpr double k_max_encoded_boundary_height_m{5.0};    ///< tallest boundary height the lookup
                                                          ///< accepts above its road [m]
constexpr double k_boundary_below_road_tolerance_m{1.0};  ///< how far a road may sit above the
                                                          ///< boundary [m]
constexpr double k_road_level_xy_gap_m{2.0};  ///< XY gap needed to prefer one road level over
                                              ///< another [m]
constexpr double k_boundary_inside_lanelet_tolerance_m{0.2};  ///< how far a query may sit inside a
                                                              ///< lanelet and still match it [m]

/**
 * @brief Height class of an uncrossable boundary segment.
 */
enum class BoundaryHeightClass {
  LOW,   ///< the shrunk footprint is used
  HIGH,  ///< the full footprint is used
};

/**
 * @brief Road associated with one query point.
 */
struct RoadUnderPoint
{
  lanelet::ConstLanelet lanelet;  ///< road or shoulder lanelet under the query point
  double xy_distance_m{0.0};      ///< XY distance from the query point to the centerline [m]
  double road_z{0.0};             ///< centerline z at the closest XY point [m]
};

/**
 * @brief Road associated with each end of an uncrossable boundary segment.
 */
struct RoadUnderSegment
{
  RoadUnderPoint start;  ///< road under the segment start
  RoadUnderPoint end;    ///< road under the segment end
};

/**
 * @brief Height of each end of a boundary segment above the road under that end.
 */
struct SegmentEndHeights
{
  double start_m{0.0};  ///< start z minus start road z [m]
  double end_m{0.0};    ///< end z minus end road z [m]
};

/**
 * @brief Height class of a segment, with the road z used for that class.
 */
struct SegmentHeightClassification
{
  BoundaryHeightClass height_class{BoundaryHeightClass::HIGH};  ///< low or high class
  std::optional<double> start_road_z;  ///< road z under the start, empty if no road was found
  std::optional<double> end_road_z;    ///< road z under the end, empty if no road was found
};

/**
 * @brief Find the road under one query point.
 * @details Road and shoulder lanelets are searched in XY with the layer index. A candidate is kept
 * when its centerline is within association_radius_m, the centerline z is at most
 * query.z + k_boundary_below_road_tolerance_m, and the query is at most
 * k_max_encoded_boundary_height_m above that centerline. A lanelet is ignored when the query point
 * lies inside it by more than k_boundary_inside_lanelet_tolerance_m. Candidates whose road z values
 * are within k_road_level_separation_m form one level. If there is one level, the nearest candidate
 * in XY is used. If there are several levels, the closest level is used only when its nearest road
 * is at least k_road_level_xy_gap_m closer in XY than every other level. Otherwise the lookup
 * fails.
 * @param[in] lanelet_map map that holds the lanelets and their centerlines
 * @param[in] query 3D query point
 * @param[in] association_radius_m maximum XY distance from the query point to a centerline [m]
 * @return associated road, or nullopt if no unique road level is found
 */
[[nodiscard]] std::optional<RoadUnderPoint> find_road_under_point(
  const lanelet::LaneletMap & lanelet_map, const autoware_utils_geometry::Point3d & query,
  double association_radius_m = k_road_association_radius_m);

/**
 * @brief Find the road under each end of a boundary segment.
 * @details Each end is looked up on its own. The lookup fails only when either end has no unique
 * road. The two ends may sit on different road levels.
 * @param[in] lanelet_map map that holds the lanelets and their centerlines
 * @param[in] segment 3D boundary segment
 * @param[in] association_radius_m maximum XY distance from an end to a centerline [m]
 * @return associated roads, or nullopt if either end has no unique road
 */
[[nodiscard]] std::optional<RoadUnderSegment> find_road_under_segment(
  const lanelet::LaneletMap & lanelet_map, const Segment3d & segment,
  double association_radius_m = k_road_association_radius_m);

/**
 * @brief Calculate the height of each segment end above the road under that end.
 * @details The height of an end is the end z minus the road z already stored for that end.
 * @param[in] segment 3D boundary segment
 * @param[in] road roads associated with the two ends
 * @return height of the start and of the end [m], or nullopt if a height cannot be computed
 */
[[nodiscard]] std::optional<SegmentEndHeights> calc_segment_height(
  const Segment3d & segment, const RoadUnderSegment & road);

/**
 * @brief Classify a boundary segment as low or high.
 * @details A threshold that is not more than 0.0 turns the split off, and the segment is high. The
 * road lookup still runs, so the returned road z values remain available. A segment with no unique
 * road is high, so the full footprint is used. Otherwise the segment is high if at least one end is
 * at height_threshold_m or more, and low otherwise. If a road z is missing, the later overpass
 * filter can fall back to the segment z.
 * @param[in] lanelet_map map that holds the lanelets and their centerlines
 * @param[in] segment 3D boundary segment
 * @param[in] height_threshold_m height at or above which a segment is high [m]
 * @return height class and the road z under each end
 */
[[nodiscard]] SegmentHeightClassification classify_segment(
  const lanelet::LaneletMap & lanelet_map, const Segment3d & segment, double height_threshold_m);

/**
 * @brief Cache of road lookups keyed by the query point.
 * @details Adjacent segments share an endpoint, so a map-load split can reuse that lookup.
 */
class RoadUnderPointCache
{
public:
  /**
   * @brief Construct a cache for one map.
   * @param[in] lanelet_map map that holds the lanelets and their centerlines
   */
  explicit RoadUnderPointCache(const lanelet::LaneletMap & lanelet_map);

  /**
   * @brief Find the road under one query point, reusing a previous lookup of the same point.
   * @param[in] query 3D query point
   * @return associated road, or nullopt if no unique road level is found
   */
  [[nodiscard]] std::optional<RoadUnderPoint> find(const autoware_utils_geometry::Point3d & query);

private:
  struct PointKey
  {
    std::uint64_t x_bits{0};
    std::uint64_t y_bits{0};
    std::uint64_t z_bits{0};

    [[nodiscard]] bool operator==(const PointKey & rhs) const noexcept
    {
      return x_bits == rhs.x_bits && y_bits == rhs.y_bits && z_bits == rhs.z_bits;
    }
  };

  struct PointKeyHash
  {
    [[nodiscard]] size_t operator()(const PointKey & key) const noexcept;
  };

  const lanelet::LaneletMap * lanelet_map_;
  std::unordered_map<PointKey, std::optional<RoadUnderPoint>, PointKeyHash> cache_;
};

/**
 * @brief Classify a boundary segment as low or high, reusing cached road lookups.
 * @param[in] cache road lookup cache for the same map
 * @param[in] segment 3D boundary segment
 * @param[in] height_threshold_m height at or above which a segment is high [m]
 * @return height class and the road z under each end
 */
[[nodiscard]] SegmentHeightClassification classify_segment(
  RoadUnderPointCache & cache, const Segment3d & segment, double height_threshold_m);

}  // namespace autoware::boundary_departure_checker::boundary_height

#endif  // AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__BOUNDARY_HEIGHT_HPP_
