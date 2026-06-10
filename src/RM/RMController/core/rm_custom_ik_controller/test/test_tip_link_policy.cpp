#include "gtest/gtest.h"

#include <vector>

#include "rm_custom_ik_controller/tip_link_policy.hpp"

TEST(TipLinkPolicyTest, keep_configured_tip_when_non_empty)
{
    const std::vector<std::string> group_links{"base_link", "joint_1_link", "joint_2_link"};
    const auto result = rm_custom_ik_controller::select_tip_link(
        "right_tool0",
        "right_end_link",
        group_links);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.tip_link, "right_tool0");
    EXPECT_FALSE(result.selected_from_srdf_unique_tip);
    EXPECT_FALSE(result.selected_from_group_tail_fallback);
}

TEST(TipLinkPolicyTest, select_srdf_unique_tip_when_config_is_empty)
{
    const std::vector<std::string> group_links{"base_link", "joint_1_link", "joint_2_link"};
    const auto result = rm_custom_ik_controller::select_tip_link(
        "",
        "right_end_link",
        group_links);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.tip_link, "right_end_link");
    EXPECT_TRUE(result.selected_from_srdf_unique_tip);
    EXPECT_FALSE(result.selected_from_group_tail_fallback);
}

TEST(TipLinkPolicyTest, fallback_to_group_tail_when_no_config_and_no_srdf_tip)
{
    const std::vector<std::string> group_links{"base_link", "joint_1_link", "joint_2_link"};
    const auto result = rm_custom_ik_controller::select_tip_link(
        "",
        "",
        group_links);

    EXPECT_TRUE(result.valid);
    EXPECT_EQ(result.tip_link, "joint_2_link");
    EXPECT_FALSE(result.selected_from_srdf_unique_tip);
    EXPECT_TRUE(result.selected_from_group_tail_fallback);
}

TEST(TipLinkPolicyTest, reject_when_no_tip_candidates_exist)
{
    const std::vector<std::string> group_links{};
    const auto result = rm_custom_ik_controller::select_tip_link(
        "",
        "",
        group_links);

    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.tip_link.empty());
    EXPECT_FALSE(result.selected_from_srdf_unique_tip);
    EXPECT_FALSE(result.selected_from_group_tail_fallback);
}

TEST(TipLinkPolicyTest, validate_rejects_tip_missing_in_robot_model)
{
    const auto result = rm_custom_ik_controller::validate_tip_link_for_ik(false, false);
    EXPECT_EQ(result, rm_custom_ik_controller::TipLinkValidationResult::kNotInRobotModel);
}

TEST(TipLinkPolicyTest, validate_rejects_tip_not_supported_by_ik_even_if_in_group)
{
    const auto result = rm_custom_ik_controller::validate_tip_link_for_ik(true, false);
    EXPECT_EQ(result, rm_custom_ik_controller::TipLinkValidationResult::kIkUnsupported);
}

TEST(TipLinkPolicyTest, validate_accepts_tip_supported_by_ik)
{
    const auto result = rm_custom_ik_controller::validate_tip_link_for_ik(true, true);
    EXPECT_EQ(result, rm_custom_ik_controller::TipLinkValidationResult::kOk);
}

TEST(TipLinkPolicyTest, retry_reselection_uses_config_source_not_previous_runtime_tip)
{
    const std::vector<std::string> group_links{"base_link", "joint_1_link", "joint_2_link"};
    const std::string configured_tip = "";
    std::string runtime_tip;

    const auto first_selection = rm_custom_ik_controller::select_tip_link(
        configured_tip,
        "srdf_tip_a",
        group_links);
    EXPECT_TRUE(first_selection.valid);
    EXPECT_EQ(first_selection.tip_link, "srdf_tip_a");
    EXPECT_EQ(
        rm_custom_ik_controller::validate_tip_link_for_ik(true, false),
        rm_custom_ik_controller::TipLinkValidationResult::kIkUnsupported);
    EXPECT_TRUE(runtime_tip.empty());

    const auto second_selection = rm_custom_ik_controller::select_tip_link(
        configured_tip,
        "srdf_tip_b",
        group_links);
    EXPECT_TRUE(second_selection.valid);
    EXPECT_EQ(second_selection.tip_link, "srdf_tip_b");
    const auto second_validation =
        rm_custom_ik_controller::validate_tip_link_for_ik(true, true);
    EXPECT_EQ(second_validation, rm_custom_ik_controller::TipLinkValidationResult::kOk);
    runtime_tip = second_selection.tip_link;

    EXPECT_EQ(runtime_tip, "srdf_tip_b");
}
