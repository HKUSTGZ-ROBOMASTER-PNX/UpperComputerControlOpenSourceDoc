#ifndef RM_CUSTOM_IK_CONTROLLER__TIP_LINK_POLICY_HPP_
#define RM_CUSTOM_IK_CONTROLLER__TIP_LINK_POLICY_HPP_

#pragma once

#include <string>
#include <vector>

namespace rm_custom_ik_controller
{

struct TipLinkSelectionResult
{
    bool valid{false};
    std::string tip_link{};
    bool selected_from_srdf_unique_tip{false};
    bool selected_from_group_tail_fallback{false};
};

enum class TipLinkValidationResult
{
    kOk = 0,
    kNotInRobotModel,
    kIkUnsupported,
};

inline TipLinkSelectionResult select_tip_link(
    const std::string & configured_tip_link,
    const std::string & srdf_unique_tip_link,
    const std::vector<std::string> & group_link_names)
{
    TipLinkSelectionResult result;

    if (!configured_tip_link.empty()) {
        result.valid = true;
        result.tip_link = configured_tip_link;
        return result;
    }

    if (!srdf_unique_tip_link.empty()) {
        result.valid = true;
        result.tip_link = srdf_unique_tip_link;
        result.selected_from_srdf_unique_tip = true;
        return result;
    }

    if (!group_link_names.empty()) {
        result.valid = true;
        result.tip_link = group_link_names.back();
        result.selected_from_group_tail_fallback = true;
        return result;
    }

    return result;
}

inline TipLinkValidationResult validate_tip_link_for_ik(
    bool tip_exists_in_robot_model,
    bool tip_supported_by_group_ik)
{
    if (!tip_exists_in_robot_model) {
        return TipLinkValidationResult::kNotInRobotModel;
    }
    if (!tip_supported_by_group_ik) {
        return TipLinkValidationResult::kIkUnsupported;
    }
    return TipLinkValidationResult::kOk;
}

}  // namespace rm_custom_ik_controller

#endif  // RM_CUSTOM_IK_CONTROLLER__TIP_LINK_POLICY_HPP_
