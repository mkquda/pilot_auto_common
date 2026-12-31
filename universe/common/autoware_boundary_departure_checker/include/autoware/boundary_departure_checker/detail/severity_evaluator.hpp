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

#ifndef AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__SEVERITY_EVALUATOR_HPP_
#define AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__SEVERITY_EVALUATOR_HPP_

#include "autoware/boundary_departure_checker/detail/data_structs.hpp"
#include "autoware/boundary_departure_checker/parameters.hpp"

#include <autoware_vehicle_info_utils/vehicle_info.hpp>

#include <optional>

namespace autoware::boundary_departure_checker::severity_evaluator
{
/**
 * @brief Filter projections and assign departure types based on parameters.
 * @param[in] side_value list of projections for a side
 * @param[in] param checker parameters
 * @param[in] min_braking_dist minimum braking distance [m]
 * @return filtered projections with assigned types
 */
ProjectionsToBound filter_and_assign_departure_types(
  const ProjectionsToBound & side_value, const UncrossableBoundaryDepartureParam & param,
  const double min_braking_dist);

/**
 * @brief Apply backward buffer to projections and filter them.
 * @param[in] side_value list of projections for a side
 * @param[in] param checker parameters
 * @return evaluated critical point pair if found
 */
std::optional<DeparturePointPair> apply_backward_buffer_and_filter(
  const ProjectionsToBound & side_value, const UncrossableBoundaryDepartureParam & param);

/**
 * @brief Assign departure type based on evaluation metrics and thresholds.
 * @param[in] metrics evaluation metrics
 * @param[in] thresholds departure check thresholds
 * @return assigned departure type
 */
DepartureType assign_departure_type(
  const ProjectionEvaluationMetrics & metrics, const DepartureCheckThresholds & thresholds);

/**
 * @brief Evaluate the severity of projections for both sides.
 * @param[in] projections_to_bound projections for both sides
 * @param[in] param checker parameters
 * @param[in] ego_state current ego dynamic state
 * @return evaluated critical point pairs for both sides
 */
Side<std::optional<DeparturePointPair>> evaluate_projections_severity(
  const Side<ProjectionsToBound> & projections_to_bound,
  const UncrossableBoundaryDepartureParam & param, const EgoDynamicState & ego_state);

/**
 * @brief Combine the high-tree and low-tree evaluation results.
 * @details A missing pass is ignored. On each side, the more severe departure is kept. Two CRITICAL
 * results keep the earlier departure, then the smaller lateral distance. Two NEAR_BOUNDARY results
 * or two NONE results keep the smaller lateral distance, then the earlier departure.
 * @param[in] high_result evaluation of the high tree with the full footprint
 * @param[in] low_result evaluation of the low tree with the low boundary footprint
 * @return combined result, or nullopt if both passes found nothing
 */
[[nodiscard]] std::optional<Side<std::optional<DeparturePointPair>>> combine_evaluation_results(
  const std::optional<Side<std::optional<DeparturePointPair>>> & high_result,
  const std::optional<Side<std::optional<DeparturePointPair>>> & low_result);

/**
 * @brief Check if any side has a critical departure.
 * @param[in] evaluated_projections evaluated critical point pairs for both sides
 * @return true if critical
 */
bool is_critical(const Side<std::optional<DeparturePointPair>> & evaluated_projections);

/**
 * @brief Check if any side is near an uncrossable boundary.
 * @param[in] evaluated_projections evaluated departure point pairs for both sides
 * @return true if near boundary
 */
bool is_near_boundary(const Side<std::optional<DeparturePointPair>> & evaluated_projections);

/**
 * @brief Get the smallest lateral distance to an uncrossable boundary among both sides.
 * @param[in] evaluated_projections evaluated departure point pairs for both sides
 * @return minimum lateral distance [m], or the maximum double value if no projection exists
 */
double get_min_lateral_distance_to_bound(
  const Side<std::optional<DeparturePointPair>> & evaluated_projections);

/**
 * @brief Calculate minimum braking distance.
 * @param[in] ego_state current ego dynamic state
 * @param[in] param checker parameters
 * @return minimum braking distance [m]
 */
double calc_minimum_braking_distance(
  const EgoDynamicState & ego_state, const UncrossableBoundaryDepartureParam & param);

}  // namespace autoware::boundary_departure_checker::severity_evaluator

#endif  // AUTOWARE__BOUNDARY_DEPARTURE_CHECKER__DETAIL__SEVERITY_EVALUATOR_HPP_
