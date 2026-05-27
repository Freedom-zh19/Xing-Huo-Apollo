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

#include "modules/planning/tasks/lane_change_path/lane_change_path.h"

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "cyber/time/clock.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_interface_base/task_base/common/path_generation.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_assessment_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_bounds_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_optimizer_util.h"

namespace apollo {
namespace planning {

using apollo::common::ErrorCode;
using apollo::common::Status;
using apollo::common::VehicleConfigHelper;
using apollo::common::math::Box2d;
using apollo::common::math::Polygon2d;
using apollo::common::math::Vec2d;
using apollo::cyber::Clock;

constexpr double kIntersectionClearanceDist = 20.0;
constexpr double kJunctionClearanceDist = 15.0;

bool LaneChangePath::Init(
        const std::string& config_dir,
        const std::string& name,
        const std::shared_ptr<DependencyInjector>& injector) {
    if (!Task::Init(config_dir, name, injector)) {
        return false;
    }
    // Load the config this task.
    return Task::LoadConfig<LaneChangePathConfig>(&config_);
}

apollo::common::Status LaneChangePath::Process(Frame* frame, ReferenceLineInfo* reference_line_info) {
    AINFO << "1";
    // 更新换道状态机
    UpdateLaneChangeStatus();
    const auto& status = injector_->planning_context()->mutable_planning_status()->mutable_change_lane()->status();
    if (!reference_line_info->IsChangeLanePath() || reference_line_info->path_reusable()) {
        ADEBUG << "Skip this time" << reference_line_info->IsChangeLanePath() << "path reusable"
               << reference_line_info->path_reusable();
        return Status::OK();
    }
    // 如果换道状态不是IN_CHANGE_LANE（进行中），返回错误
    if (status != ChangeLaneStatus::IN_CHANGE_LANE) {
        ADEBUG << injector_->planning_context()->mutable_planning_status()->mutable_change_lane()->DebugString();
        return Status(ErrorCode::PLANNING_ERROR, "Not satisfy lane change  conditions");
    }
    std::vector<PathBoundary> candidate_path_boundaries;
    std::vector<PathData> candidate_path_data;

    GetStartPointSLState();
    // 决定路径边界（可行驶的横向范围）
    if (!DecidePathBounds(&candidate_path_boundaries)) {
        return Status(ErrorCode::PLANNING_ERROR, "lane change path bounds failed");
    }
    // 基于边界优化生成候选路径
    if (!OptimizePath(candidate_path_boundaries, &candidate_path_data)) {
        return Status(ErrorCode::PLANNING_ERROR, "lane change path optimize failed");
    }
    // 评估候选路径，选出最终安全路径
    if (!AssessPath(&candidate_path_data, reference_line_info->mutable_path_data())) {
        return Status(ErrorCode::PLANNING_ERROR, "No valid lane change path");
    }

    return Status::OK();
}

bool LaneChangePath::DecidePathBounds(std::vector<PathBoundary>* boundary) {
    boundary->emplace_back();
    auto& path_bound = boundary->back();
    double path_narrowest_width = 0;
    // 1. Initialize the path boundaries to be an indefinitely large area.
    // 初始化边界为无限大
    if (!PathBoundsDeciderUtil::InitPathBoundary(*reference_line_info_, &path_bound, init_sl_state_)) {
        const std::string msg = "Failed to initialize path boundaries.";
        AERROR << msg;
        return false;
    }
    // 2. Decide a rough boundary based on lane info and ADC's position
    // 基于自车道信息收窄边界
    if (!PathBoundsDeciderUtil::GetBoundaryFromSelfLane(*reference_line_info_, init_sl_state_, &path_bound)) {
        AERROR << "Failed to decide a rough boundary based on self lane.";
        return false;
    }
    // 基于自车位置扩展边界
    if (!PathBoundsDeciderUtil::ExtendBoundaryByADC(
                *reference_line_info_, init_sl_state_, config_.extend_adc_buffer(), &path_bound)) {
        AERROR << "Failed to decide a rough boundary based on adc.";
        return false;
    }

    // 3. Remove the S-length of target lane out of the path-bound.
    // 处理换道禁止区
    GetBoundaryFromLaneChangeForbiddenZone(&path_bound);

    path_bound.set_label("regular/lane_change");

    PathBound temp_path_bound = path_bound;
    std::string blocking_obstacle_id;
    std::vector<SLPolygon> obs_sl_polygons;
    // 基于静态障碍物进一步收紧边界
    PathBoundsDeciderUtil::GetSLPolygons(*reference_line_info_, &obs_sl_polygons, init_sl_state_);
    if (!PathBoundsDeciderUtil::GetBoundaryFromStaticObstacles(
                *reference_line_info_,
                &obs_sl_polygons,
                init_sl_state_,
                &path_bound,
                &blocking_obstacle_id,
                &path_narrowest_width)) {
        AERROR << "Failed to decide fine tune the boundaries after "
                  "taking into consideration all static obstacles.";
        return false;
    }

    // Append some extra path bound points to avoid zero-length path data.
    // 补点避免零长度路径
    int counter = 0;
    while (!blocking_obstacle_id.empty() && path_bound.size() < temp_path_bound.size()
           && counter < FLAGS_num_extra_tail_bound_point) {
        path_bound.push_back(temp_path_bound[path_bound.size()]);
        counter++;
    }
    path_bound.set_blocking_obstacle_id(blocking_obstacle_id);
    RecordDebugInfo(path_bound, path_bound.label(), reference_line_info_);
    return true;
}

// 基于边界优化生成候选路径
bool LaneChangePath::OptimizePath(
        const std::vector<PathBoundary>& path_boundaries,
        std::vector<PathData>* candidate_path_data) {
    // 优化器的配置（权重、迭代次数、边界惩罚等）
    const auto& config = config_.path_optimizer_config();
    const ReferenceLine& reference_line = reference_line_info_->reference_line();
    // 终点的期望横向状态[l, dl, ddl] = [0, 0, 0]
    std::array<double, 3> end_state = {0.0, 0.0, 0.0};
    // 遍历每个路径边界
    for (const auto& path_boundary : path_boundaries) {
        size_t path_boundary_size = path_boundary.boundary().size();
        // 边界点数 ≤1 意味着无法优化，直接返回失败
        if (path_boundary_size <= 1U) {
            AERROR << "Get invalid path boundary with size: " << path_boundary_size;
            return false;
        }
        std::vector<double> opt_l, opt_dl, opt_ddl;
        // 计算二阶导（ddl）边界
        std::vector<std::pair<double, double>> ddl_bounds;
        PathOptimizerUtil::CalculateAccBound(path_boundary, reference_line, &ddl_bounds);
        // 估计加加速度Jerk的边界
        const double jerk_bound = PathOptimizerUtil::EstimateJerkBoundary(std::fmax(init_sl_state_.first[1], 1e-12));
        // 只要在边界内，优化器自行决定最平滑的路径，而不强制贴近中心线
        std::vector<double> ref_l(path_boundary_size, 0);
        std::vector<double> weight_ref_l(path_boundary_size, 0);

        // 调用优化器进行路径优化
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
        // 如果优化成功，构造路径数据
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
        }
    }
    if (candidate_path_data->empty()) {
        return false;
    }
    return true;
}

// 评估候选路径，选出最终安全路径
bool LaneChangePath::AssessPath(std::vector<PathData>* candidate_path_data, PathData* final_path) {
    std::vector<PathData> valid_path_data;
    // 遍历所有候选路径，对每条路径调用 IsValidRegularPath 进行有效性检查
    // 有效的路径放在valid_path_data中
    for (auto& curr_path_data : *candidate_path_data) {
        if (PathAssessmentDeciderUtil::IsValidRegularPath(*reference_line_info_, curr_path_data)) {
            SetPathInfo(&curr_path_data);
            if (reference_line_info_->SDistanceToDestination() < FLAGS_path_trim_destination_threshold) {
                PathAssessmentDeciderUtil::TrimTailingOutLanePoints(&curr_path_data);
            }
            if (curr_path_data.Empty()) {
                AINFO << "lane change path is empty after trimed";
                continue;
            }
            valid_path_data.push_back(curr_path_data);
        }
    }
    if (valid_path_data.empty()) {
        AINFO << "All lane change path are not valid";
        return false;
    }

    // // ---- 选择变道幅度最大（横向位移最大）的路径 ----
    // auto best_it = valid_path_data.begin();
    // double max_shift = 0.0;
    // const ReferenceLine& ref_line = reference_line_info_->reference_line();

    // for (auto it = valid_path_data.begin(); it != valid_path_data.end(); ++it) {
    //     const auto& path = it->discretized_path();
    //     if (path.size() < 2)
    //         continue;

    //     // Convert first and last point to SL
    //     SLPoint sl_start, sl_end;
    //     ref_line.XYToSL(path.front(), &sl_start);
    //     ref_line.XYToSL(path.back(), &sl_end);
    //     double shift = std::fabs(sl_end.l() - sl_start.l());

    //     if (shift > max_shift) {
    //         max_shift = shift;
    //         best_it = it;
    //     }
    // }
    // *final_path = *best_it;
    *final_path = valid_path_data[0];

    RecordDebugInfo(*final_path, final_path->path_label(), reference_line_info_);
    return true;
}

// 换道状态机
// 有三种状态。CHANGE_LANE_FINISHED ：换道已完成（或从未开始），
// IN_CHANGE_LANE：正在执行换道中，CHANGE_LANE_FAILED：换道失败
void LaneChangePath::UpdateLaneChangeStatus() {
    std::string change_lane_id;
    auto* prev_status = injector_->planning_context()->mutable_planning_status()->mutable_change_lane();
    double now = Clock::NowInSeconds();
    // Init lane change status
    // 初始化
    if (!prev_status->has_status()) {
        UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED, "");
        return;
    }
    // 没有多个 ReferenceLine（即不需要换道），将状态设置为CHANGE_LANE_FINISHED
    bool has_change_lane = frame_->reference_line_info().size() > 1;
    if (!has_change_lane) {
        if (prev_status->status() == ChangeLaneStatus::IN_CHANGE_LANE) {
            UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED, prev_status->path_id());
        }
        return;
    }
    // has change lane
    if (reference_line_info_->IsChangeLanePath()) {
        const auto* history_frame = injector_->frame_history()->Latest();
        // 检查上一帧是否成功
        if (!CheckLastFrameSucceed(history_frame)) {
            UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FAILED, change_lane_id);
            is_exist_lane_change_start_position_ = false;
            return;
        }
        // 判断当前是否可以安全换道
        is_clear_to_change_lane_ = IsClearToChangeLane(reference_line_info_);
        // 获取当前换道目标车道的 ID
        change_lane_id = reference_line_info_->Lanes().Id();
        ADEBUG << "change_lane_id" << change_lane_id;
        // 如果冻结时间已过，则重新进入 IN_CHANGE_LANE（尝试再次换道）
        if (prev_status->status() == ChangeLaneStatus::CHANGE_LANE_FAILED) {
            if (now - prev_status->timestamp() > config_.change_lane_fail_freeze_time()) {
                UpdateStatus(now, ChangeLaneStatus::IN_CHANGE_LANE, change_lane_id);
                ADEBUG << "change lane again after failed";
            }
            return;
            // 成功换道后需要冷却一段时间（change_lane_success_freeze_time）。冷却结束后，允许再次进入IN_CHANGE_LANE
        } else if (prev_status->status() == ChangeLaneStatus::CHANGE_LANE_FINISHED) {
            if (now - prev_status->timestamp() > config_.change_lane_success_freeze_time()) {
                UpdateStatus(now, ChangeLaneStatus::IN_CHANGE_LANE, change_lane_id);
                AINFO << "change lane again after success";
            }
            // 如果正在换道中，但本次换道的目标车道ID与历史记录的ID不同，说明已经完成了换道，标记为FINISHED
        } else if (prev_status->status() == ChangeLaneStatus::IN_CHANGE_LANE) {
            if (prev_status->path_id() != change_lane_id) {
                AINFO << "change_lane_id" << change_lane_id << "prev" << prev_status->path_id();
                UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED, prev_status->path_id());
            }
        }
    }
}

bool LaneChangePath::IsClearToChangeLane(ReferenceLineInfo* reference_line_info) {
    const double ego_start_s = reference_line_info->AdcSlBoundary().start_s();
    const double ego_end_s = reference_line_info->AdcSlBoundary().end_s();
    const double ego_center_s = 0.5 * (ego_start_s + ego_end_s);
    const double ego_v = std::fabs(reference_line_info->vehicle_state().linear_velocity());

    // ===== 星火赛题安全参数 =====
    // 目标：前车只要在本车前方即可快速变道；后车必须满足距离和 TTC。
    static constexpr double kSameDirectionSafeTime = 1.5;
    static constexpr double kBackwardMinSafeDistanceSameDirection = 8.0;
    static constexpr double kBackwardMinSafeDistanceOppositeDirection = 15.0;
    static constexpr double kRearVehicleMinTtc = 2.0;
    static constexpr double kDistanceBuffer = 0.5;
    static constexpr double kCheckObstacleSDistance = 80.0;
    static constexpr double kFrontVehicleMinPassGap = 0.5;

    for (const auto* obstacle : reference_line_info->path_decision()->obstacles().Items()) {
        if (obstacle->IsVirtual()) {
            continue;
        }

        // 这里主要判断目标车道动态车辆。
        // 静态障碍物由路径边界和 PathDecider 处理。
        if (obstacle->IsStatic()) {
            continue;
        }

        double start_s = std::numeric_limits<double>::max();
        double end_s = -std::numeric_limits<double>::max();
        double start_l = std::numeric_limits<double>::max();
        double end_l = -std::numeric_limits<double>::max();

        for (const auto& p : obstacle->PerceptionPolygon().points()) {
            apollo::common::SLPoint sl_point;
            reference_line_info->reference_line().XYToSL(p, &sl_point);

            start_s = std::fmin(start_s, sl_point.s());
            end_s = std::fmax(end_s, sl_point.s());
            start_l = std::fmin(start_l, sl_point.l());
            end_l = std::fmax(end_l, sl_point.l());
        }

        const double obstacle_center_s = 0.5 * (start_s + end_s);

        // 离自车太远的动态障碍物不参与变道安全判断。
        if (std::fabs(obstacle_center_s - ego_center_s) > kCheckObstacleSDistance) {
            continue;
        }

        // 判断障碍物是否在目标变道参考线所在车道范围内。
        if (reference_line_info->IsChangeLanePath()) {
            double left_width = 0.0;
            double right_width = 0.0;

            reference_line_info->mutable_reference_line()->GetLaneWidth(
                    obstacle_center_s, &left_width, &right_width);

            if (end_l < -right_width || start_l > left_width) {
                continue;
            }
        }

        // 判断目标车是否与自车同向。
        bool same_direction = true;
        if (obstacle->HasTrajectory()) {
            const double obstacle_moving_direction =
                    obstacle->Trajectory().trajectory_point(0).path_point().theta();

            const auto& vehicle_state = reference_line_info->vehicle_state();
            double vehicle_moving_direction = vehicle_state.heading();

            if (vehicle_state.gear() == canbus::Chassis::GEAR_REVERSE) {
                vehicle_moving_direction =
                        common::math::NormalizeAngle(vehicle_moving_direction + M_PI);
            }

            const double heading_difference = std::fabs(common::math::NormalizeAngle(
                    obstacle_moving_direction - vehicle_moving_direction));

            same_direction = heading_difference < M_PI / 2.0;
        }

        const double obstacle_v = std::fabs(obstacle->speed());

        double backward_safe_distance = 0.0;
        if (same_direction) {
            // 目标车道后车：如果后车更快，需要更大的后向安全距离。
            backward_safe_distance = std::fmax(
                    kBackwardMinSafeDistanceSameDirection,
                    kBackwardMinSafeDistanceSameDirection
                            + std::fmax(0.0, obstacle_v - ego_v) * kSameDirectionSafeTime);
        } else {
            // 对向车或方向异常，使用更保守的后向安全距离。
            backward_safe_distance = kBackwardMinSafeDistanceOppositeDirection;
        }

        const double rear_gap = ego_start_s - end_s;
        const double front_gap = start_s - ego_end_s;

        const bool obstacle_behind = end_s < ego_start_s;
        const bool obstacle_ahead = start_s > ego_end_s;
        const bool obstacle_overlap = !obstacle_behind && !obstacle_ahead;

        bool blocking = false;

        // 障碍物与自车纵向重叠，禁止变道。
        if (obstacle_overlap) {
            blocking = true;
            AINFO << "Lane change blocked by overlap obstacle: " << obstacle->Id()
                  << ", start_s: " << start_s << ", end_s: " << end_s
                  << ", ego_start_s: " << ego_start_s << ", ego_end_s: " << ego_end_s;
        }

        // ===== 目标车道后车检查 =====
        if (obstacle_behind) {
            const double relative_speed = obstacle_v - ego_v;

            if (rear_gap < backward_safe_distance) {
                blocking = true;
            }

            // 后车比自车快，计算 TTC。
            if (relative_speed > 0.1) {
                const double rear_ttc = rear_gap / relative_speed;
                if (rear_ttc < kRearVehicleMinTtc) {
                    blocking = true;
                }
            }

            ADEBUG << "Lane change rear obstacle[" << obstacle->Id()
                   << "] rear_gap: " << rear_gap
                   << ", ego_v: " << ego_v
                   << ", obstacle_v: " << obstacle_v
                   << ", required_rear_gap: " << backward_safe_distance
                   << ", blocking: " << blocking;
        }

        // ===== 目标车道前车检查：快速变道版 =====
        // 只要目标车道前车在本车前方，且没有与本车纵向重叠，就允许变道。
        // 不再因为前车距离短而阻塞变道，仅保留极小防重叠间隙。
        if (obstacle_ahead) {
            if (front_gap < kFrontVehicleMinPassGap) {
                blocking = true;
                AINFO << "Lane change blocked by very close front obstacle: "
                      << obstacle->Id() << ", front_gap: " << front_gap;
            }

            ADEBUG << "Lane change front obstacle[" << obstacle->Id()
                   << "] front_gap: " << front_gap
                   << ", ego_v: " << ego_v
                   << ", obstacle_v: " << obstacle_v
                   << ", blocking: " << blocking;
        }

        // 滞回处理：只对后车做严格判断，前车不再用安全距离滞回阻塞。
        if (!blocking && obstacle_behind) {
            blocking = HysteresisFilter(
                    rear_gap,
                    backward_safe_distance,
                    kDistanceBuffer,
                    obstacle->IsLaneChangeBlocking());
        }

        auto* mutable_obstacle = reference_line_info->path_decision()->Find(obstacle->Id());
        if (blocking) {
            mutable_obstacle->SetLaneChangeBlocking(true);
            AINFO << "Lane change is blocked by obstacle: " << obstacle->Id();
            return false;
        }

        mutable_obstacle->SetLaneChangeBlocking(false);
    }

    return true;
}

void LaneChangePath::GetLaneChangeStartPoint(
        const ReferenceLine& reference_line,
        double adc_frenet_s,
        common::math::Vec2d* start_xy) {
    double lane_change_start_s = config_.lane_change_prepare_length() + adc_frenet_s;
    common::SLPoint lane_change_start_sl;
    lane_change_start_sl.set_s(lane_change_start_s);
    lane_change_start_sl.set_l(0.0);
    reference_line.SLToXY(lane_change_start_sl, start_xy);
}

void LaneChangePath::GetBoundaryFromLaneChangeForbiddenZone(PathBoundary* const path_bound) {
    // Sanity checks.
    CHECK_NOTNULL(path_bound);
    // 如果换道是安全的，立即开始换道
    if (is_clear_to_change_lane_) {
        is_exist_lane_change_start_position_ = false;
        return;
    }
    double lane_change_start_s = 0.0;
    const ReferenceLine& reference_line = reference_line_info_->reference_line();
    // If there is a pre-determined lane-change starting position, then use it;
    // otherwise, decide one.
    // 如果换道不安全，则需要计算换道起始点lane_change_start_s
    if (is_exist_lane_change_start_position_) {
        common::SLPoint point_sl;
        reference_line.XYToSL(lane_change_start_xy_, &point_sl);
        lane_change_start_s = point_sl.s();
    } else {
        // TODO(jiacheng): train ML model to learn this.
        lane_change_start_s = config_.lane_change_prepare_length() + init_sl_state_.first[0];

        // Update the lane_change_start_xy_ decided by lane_change_start_s
        GetLaneChangeStartPoint(reference_line, init_sl_state_.first[0], &lane_change_start_xy_);
    }

    // Remove the target lane out of the path-boundary, up to the decided S.
    if (lane_change_start_s < init_sl_state_.first[0]) {
        // If already passed the decided S, then return.
        return;
    }
    double adc_half_width = VehicleConfigHelper::GetConfig().vehicle_param().width() / 2.0;
    // 遍历路径边界中的每个离散点，修改 s <= lane_change_start_s 范围内的横向边界
    for (size_t i = 0; i < path_bound->size(); ++i) {
        double curr_s = (*path_bound)[i].s;
        if (curr_s > lane_change_start_s) {
            break;
        }
        // 获取当前s处的车道宽度信息
        double curr_lane_left_width = 0.0;
        double curr_lane_right_width = 0.0;
        double offset_to_map = 0.0;
        reference_line.GetOffsetToMap(curr_s, &offset_to_map);
        if (reference_line.GetLaneWidth(curr_s, &curr_lane_left_width, &curr_lane_right_width)) {
            double offset_to_lane_center = 0.0;
            reference_line.GetOffsetToMap(curr_s, &offset_to_lane_center);
            curr_lane_left_width += offset_to_lane_center;
            curr_lane_right_width -= offset_to_lane_center;
        }
        curr_lane_left_width -= offset_to_map;
        curr_lane_right_width += offset_to_map;

        (*path_bound)[i].l_lower.l = init_sl_state_.second[0] > curr_lane_left_width
                ? curr_lane_left_width + adc_half_width
                : (*path_bound)[i].l_lower.l;
        (*path_bound)[i].l_lower.l = std::fmin((*path_bound)[i].l_lower.l, init_sl_state_.second[0] - 0.1);
        (*path_bound)[i].l_upper.l = init_sl_state_.second[0] < -curr_lane_right_width
                ? -curr_lane_right_width - adc_half_width
                : (*path_bound)[i].l_upper.l;
        (*path_bound)[i].l_upper.l = std::fmax((*path_bound)[i].l_upper.l, init_sl_state_.second[0] + 0.1);
    }
}

void LaneChangePath::UpdateStatus(double timestamp, ChangeLaneStatus::Status status_code, const std::string& path_id) {
    auto* lane_change_status = injector_->planning_context()->mutable_planning_status()->mutable_change_lane();
    AINFO << "lane change update from" << lane_change_status->DebugString() << "to";
    lane_change_status->set_timestamp(timestamp);
    lane_change_status->set_path_id(path_id);
    lane_change_status->set_status(status_code);
    AINFO << lane_change_status->DebugString();
}

bool LaneChangePath::HysteresisFilter(
        const double obstacle_distance,
        const double safe_distance,
        const double distance_buffer,
        const bool is_obstacle_blocking) {
    if (is_obstacle_blocking) {
        return obstacle_distance < safe_distance + distance_buffer;
    } else {
        return obstacle_distance < safe_distance - distance_buffer;
    }
}

void LaneChangePath::SetPathInfo(PathData* const path_data) {
    std::vector<PathPointDecision> path_decision;
    PathAssessmentDeciderUtil::InitPathPointDecision(*path_data, PathData::PathPointType::IN_LANE, &path_decision);
    // Go through every path_point, and add in-lane/out-of-lane info.
    const auto& discrete_path = path_data->discretized_path();
    SLBoundary ego_sl_boundary;
    for (size_t i = 0; i < discrete_path.size(); ++i) {
        if (!GetSLBoundary(*path_data, i, reference_line_info_, &ego_sl_boundary)) {
            ADEBUG << "Unable to get SL-boundary of ego-vehicle.";
            continue;
        }
        double lane_left_width = 0.0;
        double lane_right_width = 0.0;
        double middle_s = (ego_sl_boundary.start_s() + ego_sl_boundary.end_s()) / 2.0;
        if (reference_line_info_->reference_line().GetLaneWidth(middle_s, &lane_left_width, &lane_right_width)) {
            // Rough sl boundary estimate using single point lane width
            double back_to_inlane_extra_buffer = 0.2;
            // For lane-change path, only transitioning part is labeled as
            // out-of-lane.
            if (ego_sl_boundary.start_l() > lane_left_width || ego_sl_boundary.end_l() < -lane_right_width) {
                // This means that ADC hasn't started lane-change yet.
                std::get<1>((path_decision)[i]) = PathData::PathPointType::IN_LANE;
            } else if (
                    ego_sl_boundary.start_l() > -lane_right_width + back_to_inlane_extra_buffer
                    && ego_sl_boundary.end_l() < lane_left_width - back_to_inlane_extra_buffer) {
                // This means that ADC has safely completed lane-change with margin.
                std::get<1>((path_decision)[i]) = PathData::PathPointType::IN_LANE;
            } else {
                // ADC is right across two lanes.
                std::get<1>((path_decision)[i]) = PathData::PathPointType::OUT_ON_FORWARD_LANE;
            }
        } else {
            AERROR << "reference line not ready when setting path point guide";
            return;
        }
    }
    path_data->SetPathPointDecisionGuide(std::move(path_decision));
}

bool LaneChangePath::CheckLastFrameSucceed(const apollo::planning::Frame* const last_frame) {
    if (last_frame) {
        for (const auto& reference_line_info : last_frame->reference_line_info()) {
            if (!reference_line_info.IsChangeLanePath()) {
                continue;
            }
            const auto history_trajectory_type = reference_line_info.trajectory_type();
            if (history_trajectory_type == ADCTrajectory::SPEED_FALLBACK) {
                return false;
            }
        }
    }
    return true;
}

}  // namespace planning
}  // namespace apollo
