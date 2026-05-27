/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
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

/**
 * @file
 **/

#include "modules/planning/scenarios/lane_follow/lane_follow_scenario.h"

#include "cyber/common/log.h"
#include "modules/planning/scenarios/lane_follow/lane_follow_stage.h"

namespace apollo {
namespace planning {

bool LaneFollowScenario::IsTransferable(const Scenario* other_scenario, const Frame& frame) {
    // 规划中没有lane_follow命令
    if (!frame.local_view().planning_command->has_lane_follow_command()) {
        return false;
    }
    // frame中没有参考线信息
    if (frame.reference_line_info().empty()) {
        return false;
    }
    // 都不处于其他场景
    if (other_scenario == nullptr) {
        return true;
    }
    return true;
}

}  // namespace planning
}  // namespace apollo
