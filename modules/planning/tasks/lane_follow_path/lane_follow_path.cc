/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

#include "modules/planning/tasks/lane_follow_path/lane_follow_path.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "modules/planning/planning_base/common/util/print_debug_info.h"
#include "modules/planning/planning_interface_base/task_base/common/path_generation.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_assessment_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_bounds_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_optimizer_util.h"
namespace apollo {
namespace planning {

using apollo::common::Status;

namespace {

constexpr double kRoutingCurveBoundaryRelaxBuffer = 4.0;  // m, relax both lateral sides.
// In non-U-turn / non-routing-curve scenarios, inflate the road safety boundary
// inward by this buffer. Equivalently, shrink the feasible path boundary by
// 0.5 m on both lateral sides to keep the optimized path away from road edges.
constexpr double kNormalRoadSafetyBoundaryInflationBuffer = 0.5;  // m.
constexpr double kRoutingCurveRefWeightScale = 0.05;              // Weaken routing/reference-line guidance.

// Enter curve mode as soon as the forward routing/reference line begins to turn.
// Keep curve mode with hysteresis until the forward routing/reference line becomes straight again.
constexpr double kRoutingCurveEnterLookForwardS = 20.0;  // m.
constexpr double kRoutingCurveExitLookForwardS = 30.0;  // m, keep curve mode until the forward path is stably straight.
constexpr double kRoutingCurveExitLookBackwardS
        = 33.0;                                        // m, avoid exiting while the vehicle is still leaving the curve.
constexpr double kRoutingCurveEnterHeadingDiff = 2.2;  // rad.
constexpr double kRoutingCurveExitHeadingDiff = 0.12;  // rad, about 7 deg.
constexpr double kRoutingCurveCheckStep = 2.0;         // m.
constexpr int kRoutingCurveExitConfirmCycles = 5;
constexpr double kRoutingCurveResetBackwardS = 5.0;  // m, reset latch when routing restarts.

// Static obstacles influence the reference-l before and after their SL range,
// so the optimizer starts moving away earlier instead of waiting until overlap.
constexpr double kObstacleInfluenceSBuffer = 8.0;  // m.
constexpr double kObstacleAwayKeepMargin = 0.15;   // m, keep target ref inside path bound.
// Non-U-turn scenarios only need enough lateral net clearance to static obstacles;
// U-turn/routing-curve scenarios keep the old behavior of moving toward the safer bound.
constexpr double kNormalObstacleAwayTargetClearance = 1.9;  // m.
constexpr double kNormalMaxAwayRefShift = 1.5;              // m.
constexpr double kCurveMaxAwayRefShift = 4.0;               // m.
constexpr double kNormalObstacleAwayWeightScale = 4.0;
constexpr double kCurveObstacleAwayWeightScale = 10.0;
constexpr double kMinObstacleAwayRefWeight = 5.0;

bool g_is_routing_curve_mode = false;
int g_routing_curve_exit_confirm_count = 0;
double g_last_routing_curve_check_s = -1.0;

double ClampValue(const double value, const double lower, const double upper) {
    return std::max(lower, std::min(value, upper));
}

// Normalize angle to [-pi, pi].
double NormalizeAngle(const double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

double MaxRoutingHeadingDiffFromS(
        const ReferenceLine& reference_line,
        const double start_s,
        const double look_forward_s) {
    if (look_forward_s <= 0.0) {
        return 0.0;
    }

    const double start_heading = reference_line.GetNearestReferencePoint(start_s).heading();
    double max_abs_heading_diff = 0.0;

    for (double s = start_s + kRoutingCurveCheckStep; s <= start_s + look_forward_s; s += kRoutingCurveCheckStep) {
        const double heading = reference_line.GetNearestReferencePoint(s).heading();
        max_abs_heading_diff = std::max(max_abs_heading_diff, std::fabs(NormalizeAngle(heading - start_heading)));
    }

    return max_abs_heading_diff;
}

double MaxRoutingHeadingDiffAroundS(
        const ReferenceLine& reference_line,
        const double center_s,
        const double look_backward_s,
        const double look_forward_s) {
    if (look_backward_s <= 0.0 && look_forward_s <= 0.0) {
        return 0.0;
    }

    const double center_heading = reference_line.GetNearestReferencePoint(center_s).heading();
    const double begin_s = std::max(0.0, center_s - std::max(0.0, look_backward_s));
    const double end_s = center_s + std::max(0.0, look_forward_s);
    double max_abs_heading_diff = 0.0;

    for (double s = begin_s; s <= end_s; s += kRoutingCurveCheckStep) {
        const double heading = reference_line.GetNearestReferencePoint(s).heading();
        max_abs_heading_diff = std::max(max_abs_heading_diff, std::fabs(NormalizeAngle(heading - center_heading)));
    }

    return max_abs_heading_diff;
}

bool UpdateRoutingCurveMode(const ReferenceLine& reference_line, const double start_s) {
    if (g_last_routing_curve_check_s >= 0.0 && start_s + kRoutingCurveResetBackwardS < g_last_routing_curve_check_s) {
        g_is_routing_curve_mode = false;
        g_routing_curve_exit_confirm_count = 0;
    }
    g_last_routing_curve_check_s = start_s;

    const double enter_heading_diff
            = MaxRoutingHeadingDiffFromS(reference_line, start_s, kRoutingCurveEnterLookForwardS);

    if (!g_is_routing_curve_mode) {
        if (enter_heading_diff >= kRoutingCurveEnterHeadingDiff) {
            g_is_routing_curve_mode = true;
            g_routing_curve_exit_confirm_count = 0;
            AINFO << "Enter routing curve mode, forward routing heading diff: " << enter_heading_diff;
        }
        return g_is_routing_curve_mode;
    }

    const double exit_heading_diff = MaxRoutingHeadingDiffAroundS(
            reference_line, start_s, kRoutingCurveExitLookBackwardS, kRoutingCurveExitLookForwardS);
    if (exit_heading_diff <= kRoutingCurveExitHeadingDiff) {
        ++g_routing_curve_exit_confirm_count;
        if (g_routing_curve_exit_confirm_count >= kRoutingCurveExitConfirmCycles) {
            g_is_routing_curve_mode = false;
            g_routing_curve_exit_confirm_count = 0;
            AINFO << "Exit routing curve mode, surrounding routing heading diff: " << exit_heading_diff;
        }
    } else {
        g_routing_curve_exit_confirm_count = 0;
    }

    return g_is_routing_curve_mode;
}

bool HasRoutingCurveLabel(const PathBoundary& path_boundary) {
    return path_boundary.label().find("routing_curve") != std::string::npos
            || path_boundary.label().find("uturn") != std::string::npos
            || path_boundary.label().find("Uturn") != std::string::npos
            || path_boundary.label().find("u_turn") != std::string::npos;
}

void RelaxPathBoundaryForRoutingCurve(const bool is_routing_curve, PathBoundary* path_bound) {
    if (!is_routing_curve || path_bound == nullptr || path_bound->size() == 0U) {
        return;
    }

    for (size_t i = 0; i < path_bound->size(); ++i) {
        (*path_bound)[i].l_lower.l -= kRoutingCurveBoundaryRelaxBuffer;
        (*path_bound)[i].l_upper.l += kRoutingCurveBoundaryRelaxBuffer;
    }
}

void InflateRoadSafetyBoundaryForNormalScene(const bool is_routing_curve, PathBoundary* path_bound) {
    if (is_routing_curve || path_bound == nullptr || path_bound->size() == 0U) {
        return;
    }

    for (size_t i = 0; i < path_bound->size(); ++i) {
        auto& bound_point = (*path_bound)[i];
        const double width = bound_point.l_upper.l - bound_point.l_lower.l;
        if (width <= 2.0 * kNormalRoadSafetyBoundaryInflationBuffer) {
            ADEBUG << "Skip normal road safety boundary inflation because path bound is too narrow. "
                   << "idx: " << i << ", width: " << width;
            continue;
        }

        bound_point.l_lower.l += kNormalRoadSafetyBoundaryInflationBuffer;
        bound_point.l_upper.l -= kNormalRoadSafetyBoundaryInflationBuffer;
    }
}

double LateralClearanceToObstacleSegment(const double l, const double obstacle_l_min, const double obstacle_l_max) {
    const double obs_left = std::min(obstacle_l_min, obstacle_l_max);
    const double obs_right = std::max(obstacle_l_min, obstacle_l_max);

    if (l < obs_left) {
        return obs_left - l;
    }
    if (l > obs_right) {
        return l - obs_right;
    }
    return 0.0;
}

bool IsIgnoredStaticObstacle(const Obstacle* obstacle) {
    if (obstacle == nullptr || obstacle->IsVirtual() || !obstacle->IsStatic()) {
        return true;
    }

    return obstacle->HasLongitudinalDecision() && obstacle->LongitudinalDecision().has_ignore()
            && obstacle->HasLateralDecision() && obstacle->LateralDecision().has_ignore();
}

void UpdatePathRefAwayFromStaticObstacles(
        const ReferenceLineInfo* reference_line_info,
        const PathBoundary& path_boundary,
        const bool is_routing_curve,
        std::vector<double>* ref_l,
        std::vector<double>* weight_ref_l) {
    if (reference_line_info == nullptr || ref_l == nullptr || weight_ref_l == nullptr
        || ref_l->size() != path_boundary.boundary().size()
        || weight_ref_l->size() != path_boundary.boundary().size()) {
        return;
    }

    const auto& path_decision = reference_line_info->path_decision();
    const auto& indexed_obstacles = path_decision.obstacles();
    const double max_ref_shift = is_routing_curve ? kCurveMaxAwayRefShift : kNormalMaxAwayRefShift;
    const double weight_scale = is_routing_curve ? kCurveObstacleAwayWeightScale : kNormalObstacleAwayWeightScale;

    for (size_t i = 0; i < path_boundary.boundary().size(); ++i) {
        const double curr_s = path_boundary.start_s() + static_cast<double>(i) * path_boundary.delta_s();
        const double l_lower = path_boundary[i].l_lower.l;
        const double l_upper = path_boundary[i].l_upper.l;

        if (l_upper - l_lower <= 2.0 * kObstacleAwayKeepMargin) {
            continue;
        }

        const double lower_candidate_l = l_lower + kObstacleAwayKeepMargin;
        const double upper_candidate_l = l_upper - kObstacleAwayKeepMargin;

        double lower_min_clearance = std::numeric_limits<double>::infinity();
        double upper_min_clearance = std::numeric_limits<double>::infinity();
        double old_ref_min_clearance = std::numeric_limits<double>::infinity();
        double upper_target_l = lower_candidate_l;
        double lower_target_l = upper_candidate_l;
        bool has_near_static_obstacle = false;

        const double old_ref_l = (*ref_l)[i];
        for (const auto* obstacle : indexed_obstacles.Items()) {
            if (IsIgnoredStaticObstacle(obstacle)) {
                continue;
            }

            const auto& sl_boundary = obstacle->PerceptionSLBoundary();
            if (curr_s < sl_boundary.start_s() - kObstacleInfluenceSBuffer
                || curr_s > sl_boundary.end_s() + kObstacleInfluenceSBuffer) {
                continue;
            }

            has_near_static_obstacle = true;
            lower_min_clearance = std::min(
                    lower_min_clearance,
                    LateralClearanceToObstacleSegment(lower_candidate_l, sl_boundary.start_l(), sl_boundary.end_l()));
            upper_min_clearance = std::min(
                    upper_min_clearance,
                    LateralClearanceToObstacleSegment(upper_candidate_l, sl_boundary.start_l(), sl_boundary.end_l()));
            old_ref_min_clearance = std::min(
                    old_ref_min_clearance,
                    LateralClearanceToObstacleSegment(old_ref_l, sl_boundary.start_l(), sl_boundary.end_l()));

            const double obstacle_l_min = std::min(sl_boundary.start_l(), sl_boundary.end_l());
            const double obstacle_l_max = std::max(sl_boundary.start_l(), sl_boundary.end_l());
            upper_target_l = std::max(upper_target_l, obstacle_l_max + kNormalObstacleAwayTargetClearance);
            lower_target_l = std::min(lower_target_l, obstacle_l_min - kNormalObstacleAwayTargetClearance);
        }

        if (!has_near_static_obstacle) {
            continue;
        }

        double target_l = old_ref_l;
        if (is_routing_curve) {
            // U-turn/routing-curve scenes keep the previous aggressive behavior:
            // move toward the path-bound side with larger obstacle clearance.
            target_l = upper_min_clearance >= lower_min_clearance ? upper_candidate_l : lower_candidate_l;
        } else if (old_ref_min_clearance < kNormalObstacleAwayTargetClearance) {
            // Non-U-turn scenes only move enough to reach the target net clearance,
            // avoiding unnecessary drift all the way to the opposite path boundary.
            const bool prefer_upper_side = upper_min_clearance >= lower_min_clearance;
            const bool upper_target_feasible = upper_target_l <= upper_candidate_l;
            const bool lower_target_feasible = lower_target_l >= lower_candidate_l;

            if (prefer_upper_side && upper_target_feasible) {
                target_l = upper_target_l;
            } else if (!prefer_upper_side && lower_target_feasible) {
                target_l = lower_target_l;
            } else if (upper_target_feasible) {
                target_l = upper_target_l;
            } else if (lower_target_feasible) {
                target_l = lower_target_l;
            } else {
                // Path bound is too narrow to reach the target clearance; fall back
                // to the old safer-bound behavior for this point.
                target_l = prefer_upper_side ? upper_candidate_l : lower_candidate_l;
            }
        }

        target_l = ClampValue(target_l, old_ref_l - max_ref_shift, old_ref_l + max_ref_shift);
        target_l = ClampValue(target_l, lower_candidate_l, upper_candidate_l);

        (*ref_l)[i] = target_l;
        (*weight_ref_l)[i] = std::max((*weight_ref_l)[i] * weight_scale, kMinObstacleAwayRefWeight);
    }
}

}  // namespace

bool LaneFollowPath::Init(
        const std::string& config_dir,
        const std::string& name,
        const std::shared_ptr<DependencyInjector>& injector) {
    if (!Task::Init(config_dir, name, injector)) {
        return false;
    }
    // Load the config this task.
    return Task::LoadConfig<LaneFollowPathConfig>(&config_);
}

apollo::common::Status LaneFollowPath::Process(Frame* frame, ReferenceLineInfo* reference_line_info) {
    if (!reference_line_info->path_data().Empty() || reference_line_info->path_reusable()) {
        ADEBUG << "Skip this time path empty:" << reference_line_info->path_data().Empty()
               << "path reusable: " << reference_line_info->path_reusable();
        return Status::OK();
    }
    std::vector<PathBoundary> candidate_path_boundaries;
    std::vector<PathData> candidate_path_data;

    // 获取起始点的SL状态
    GetStartPointSLState();
    if (!DecidePathBounds(&candidate_path_boundaries)) {
        AERROR << "Decide path bound failed";
        return Status::OK();
    }
    if (!OptimizePath(candidate_path_boundaries, &candidate_path_data)) {
        AERROR << "Optmize path failed";
        return Status::OK();
    }
    if (!AssessPath(&candidate_path_data, reference_line_info->mutable_path_data())) {
        AERROR << "Path assessment failed";
    }

    return Status::OK();
}

bool LaneFollowPath::DecidePathBounds(std::vector<PathBoundary>* boundary) {
    boundary->emplace_back();
    auto& path_bound = boundary->back();
    std::string blocking_obstacle_id = "";
    std::string lane_type = "";
    double path_narrowest_width = 0;
    // 1. Initialize the path boundaries to be an indefinitely large area.
    // 初始化一条“无穷大”的路径边界
    if (!PathBoundsDeciderUtil::InitPathBoundary(*reference_line_info_, &path_bound, init_sl_state_)) {
        const std::string msg = "Failed to initialize path boundaries.";
        AERROR << msg;
        return false;
    }
    std::string borrow_lane_type;
    bool is_include_adc = config_.is_extend_lane_bounds_to_include_adc()
            && !injector_->planning_context()->planning_status().path_decider().is_in_path_lane_borrow_scenario();
    // 2. Decide a rough boundary based on lane info and ADC's position
    // 基于车道信息和自车位置生成一个粗略边界
    if (!PathBoundsDeciderUtil::GetBoundaryFromSelfLane(*reference_line_info_, init_sl_state_, &path_bound)) {
        AERROR << "Failed to decide a rough boundary based on self lane.";
        return false;
    }
    if (is_include_adc) {
        PathBoundsDeciderUtil::ExtendBoundaryByADC(
                *reference_line_info_, init_sl_state_, config_.extend_buffer(), &path_bound);
    }

    bool is_routing_curve = false;
    if (path_bound.size() > 1U) {
        is_routing_curve = UpdateRoutingCurveMode(reference_line_info_->reference_line(), path_bound.start_s());
    }
    RelaxPathBoundaryForRoutingCurve(is_routing_curve, &path_bound);
    if (is_routing_curve) {
        AINFO << "Routing curve mode active, relax lane follow path boundary by " << kRoutingCurveBoundaryRelaxBuffer
              << " m on each side.";
    } else {
        InflateRoadSafetyBoundaryForNormalScene(is_routing_curve, &path_bound);
        AINFO << "Normal scene active, inflate road safety boundary by " << kNormalRoadSafetyBoundaryInflationBuffer
              << " m inward on each side.";
    }

    PrintCurves print_curve;
    const auto& path_decision = reference_line_info_->path_decision();
    const auto& indexed_obstacles = path_decision->obstacles();
    for (const auto* obs : indexed_obstacles.Items()) {
        const auto& sl_bound = obs->PerceptionSLBoundary();
        for (int i = 0; i < sl_bound.boundary_point_size(); i++) {
            std::string name = obs->Id() + "_obs_sl_boundary";
            print_curve.AddPoint(name, sl_bound.boundary_point(i).s(), sl_bound.boundary_point(i).l());
        }
    }
    print_curve.PrintToLog();
    path_bound.set_label(absl::StrCat("regular/", is_routing_curve ? "self/routing_curve" : "self"));
    // 3. Fine-tune the boundary based on static obstacles
    // 基于静态障碍物精细调整边界
    PathBound temp_path_bound = path_bound;
    std::vector<SLPolygon> obs_sl_polygons;
    PathBoundsDeciderUtil::GetSLPolygons(*reference_line_info_, &obs_sl_polygons, init_sl_state_);
    if (!PathBoundsDeciderUtil::GetBoundaryFromStaticObstacles(
                *reference_line_info_,
                &obs_sl_polygons,
                init_sl_state_,
                &path_bound,
                &blocking_obstacle_id,
                &path_narrowest_width)) {
        const std::string msg
                = "Failed to decide fine tune the boundaries after "
                  "taking into consideration all static obstacles.";
        AERROR << msg;
        return false;
    }
    // 4. Append some extra path bound points to avoid zero-length path data.
    int counter = 0;
    while (!blocking_obstacle_id.empty() && path_bound.size() < temp_path_bound.size()
           && counter < FLAGS_num_extra_tail_bound_point) {
        path_bound.push_back(temp_path_bound[path_bound.size()]);
        counter++;
    }

    // lane_follow_status update
    auto* lane_follow_status = injector_->planning_context()->mutable_planning_status()->mutable_lane_follow();
    if (!blocking_obstacle_id.empty()) {
        double current_time = ::apollo::cyber::Clock::NowInSeconds();
        lane_follow_status->set_block_obstacle_id(blocking_obstacle_id);
        if (lane_follow_status->lane_follow_block()) {
            lane_follow_status->set_block_duration(
                    lane_follow_status->block_duration() + current_time - lane_follow_status->last_block_timestamp());
        } else {
            lane_follow_status->set_block_duration(0);
            lane_follow_status->set_lane_follow_block(true);
        }
        lane_follow_status->set_last_block_timestamp(current_time);
    } else {
        if (lane_follow_status->lane_follow_block()) {
            lane_follow_status->set_block_duration(0);
            lane_follow_status->set_lane_follow_block(false);
            lane_follow_status->set_last_block_timestamp(0);
        }
    }

    ADEBUG << "Completed generating path boundaries.";
    if (init_sl_state_.second[0] > path_bound[0].l_upper.l || init_sl_state_.second[0] < path_bound[0].l_lower.l) {
        AINFO << "not in self lane maybe lane borrow or out of road. init l : " << init_sl_state_.second[0]
              << ", path_bound l: [ " << path_bound[0].l_lower.l << "," << path_bound[0].l_upper.l << " ]";
        return false;
    }
    // std::vector<std::pair<double, double>> regular_path_bound_pair;
    // for (size_t i = 0; i < path_bound.size(); ++i) {
    //   regular_path_bound_pair.emplace_back(std::get<1>(path_bound[i]),
    //                                        std::get<2>(path_bound[i]));
    // }
    path_bound.set_blocking_obstacle_id(blocking_obstacle_id);
    RecordDebugInfo(path_bound, path_bound.label(), reference_line_info_);
    return true;
}

bool LaneFollowPath::OptimizePath(
        const std::vector<PathBoundary>& path_boundaries,
        std::vector<PathData>* candidate_path_data) {
    const auto& config = config_.path_optimizer_config();
    const ReferenceLine& reference_line = reference_line_info_->reference_line();
    std::array<double, 3> end_state = {0.0, 0.0, 0.0};
    for (const auto& path_boundary : path_boundaries) {
        size_t path_boundary_size = path_boundary.boundary().size();
        if (path_boundary_size <= 1U) {
            AERROR << "Get invalid path boundary with size: " << path_boundary_size;
            return false;
        }
        std::vector<double> opt_l, opt_dl, opt_ddl;
        std::vector<std::pair<double, double>> ddl_bounds;
        PathOptimizerUtil::CalculateAccBound(path_boundary, reference_line, &ddl_bounds);
        PrintCurves print_debug;
        for (size_t i = 0; i < path_boundary_size; ++i) {
            double s = static_cast<double>(i) * path_boundary.delta_s() + path_boundary.start_s();
            double kappa = reference_line.GetNearestReferencePoint(s).kappa();
            print_debug.AddPoint("ref_kappa", s, kappa);
        }
        print_debug.PrintToLog();
        const double jerk_bound = PathOptimizerUtil::EstimateJerkBoundary(std::fmax(init_sl_state_.first[1], 1e-12));
        std::vector<double> ref_l(path_boundary_size, 0);
        std::vector<double> weight_ref_l(path_boundary_size, 0);

        // // 根据曲率阈值决定是否启用内切（防止过弯碰撞路边界）
        // const double sharp_turn_kappa_threshold = config_.sharp_turn_kappa_threshold();
        // bool is_sharp_turn = false;
        // // 遍历看有没有超阈值的点
        // for (size_t i = 0; i < path_boundary_size; ++i) {
        //     double s = static_cast<double>(i) * path_boundary.delta_s() + path_boundary.start_s();
        //     double kappa = reference_line.GetNearestReferencePoint(s).kappa();
        //     if (fabs(kappa) >= sharp_turn_kappa_threshold) {
        //         is_sharp_turn = true;
        //         break;
        //     }
        // }
        // bool is_in_path_lane_borrow_scenario
        //         = injector_->planning_context()->planning_status().path_decider().is_in_path_lane_borrow_scenario();
        // if (is_sharp_turn && (!is_in_path_lane_borrow_scenario)) {
        //     // 急弯+非变道场景：手动构造内切偏移ref_l
        //     const double gain = -5;
        //     for (size_t i = 0; i < path_boundary_size; ++i) {
        //         double s = static_cast<double>(i) * path_boundary.delta_s() + path_boundary.start_s();
        //         double kappa = reference_line.GetNearestReferencePoint(s).kappa();
        //         double desired_l = kappa * gain;
        //         // 限制在路径边界内
        //         double lower = path_boundary[i].l_lower.l;
        //         double upper = path_boundary[i].l_upper.l;
        //         ref_l[i] = std::max(lower, std::min(upper, desired_l));
        //         weight_ref_l[i] = config.path_reference_l_weight();
        //     }
        // } else {
        //     // 非急弯或非变道场景：使用原有逻辑
        //     PathOptimizerUtil::UpdatePathRefWithBound(
        //             path_boundary, config.path_reference_l_weight(), &ref_l, &weight_ref_l);
        // }

        const bool is_routing_curve = HasRoutingCurveLabel(path_boundary);
        const double path_reference_l_weight
                = config.path_reference_l_weight() * (is_routing_curve ? kRoutingCurveRefWeightScale : 1.0);
        if (is_routing_curve) {
            AINFO << "Routing curve mode active, scale path_reference_l_weight by " << kRoutingCurveRefWeightScale;
        }

        PathOptimizerUtil::UpdatePathRefWithBound(path_boundary, path_reference_l_weight, &ref_l, &weight_ref_l);

        UpdatePathRefAwayFromStaticObstacles(
                reference_line_info_, path_boundary, is_routing_curve, &ref_l, &weight_ref_l);
        bool res_opt = PathOptimizerUtil::OptimizePath(
                init_sl_state_,
                end_state,
                ref_l,
                weight_ref_l,
                path_boundary,
                ddl_bounds,
                jerk_bound,
                config,
                &opt_l,
                &opt_dl,
                &opt_ddl);
        if (res_opt) {
            auto frenet_frame_path = PathOptimizerUtil::ToPiecewiseJerkPath(
                    opt_l, opt_dl, opt_ddl, path_boundary.delta_s(), path_boundary.start_s());
            PathData path_data;
            path_data.SetReferenceLine(&reference_line);
            path_data.SetFrenetPath(std::move(frenet_frame_path));
            if (FLAGS_use_front_axe_center_in_path_planning) {
                auto discretized_path
                        = DiscretizedPath(PathOptimizerUtil::ConvertPathPointRefFromFrontAxeToRearAxe(path_data));
                path_data.SetDiscretizedPath(discretized_path);
            }
            path_data.set_path_label(path_boundary.label());
            path_data.set_blocking_obstacle_id(path_boundary.blocking_obstacle_id());
            candidate_path_data->push_back(std::move(path_data));
            PrintCurves print_path_kappa;
            for (const auto& p : candidate_path_data->back().discretized_path()) {
                print_path_kappa.AddPoint(
                        path_boundary.label() + "_path_kappa", p.s() + init_sl_state_.first[0], p.kappa());
            }
            print_path_kappa.PrintToLog();
        }
    }
    if (candidate_path_data->empty()) {
        return false;
    }
    return true;
}

bool LaneFollowPath::AssessPath(std::vector<PathData>* candidate_path_data, PathData* final_path) {
    PathData& curr_path_data = candidate_path_data->back();
    RecordDebugInfo(curr_path_data, curr_path_data.path_label(), reference_line_info_);
    if (!PathAssessmentDeciderUtil::IsValidRegularPath(*reference_line_info_, curr_path_data)) {
        AINFO << "Lane follow path is invalid";
        return false;
    }

    std::vector<PathPointDecision> path_decision;
    PathAssessmentDeciderUtil::InitPathPointDecision(curr_path_data, PathData::PathPointType::IN_LANE, &path_decision);
    curr_path_data.SetPathPointDecisionGuide(std::move(path_decision));

    if (curr_path_data.Empty()) {
        AINFO << "Lane follow path is empty after trimed";
        return false;
    }
    *final_path = curr_path_data;
    AINFO << final_path->path_label() << final_path->blocking_obstacle_id();
    reference_line_info_->MutableCandidatePathData()->push_back(*final_path);
    reference_line_info_->SetBlockingObstacle(curr_path_data.blocking_obstacle_id());
    return true;
}

}  // namespace planning
}  // namespace apollo