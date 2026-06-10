#include <memory>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/parameter.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rm_custom_ik_controller/rm_custom_ik_controller.hpp"

class ParameterValidationTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok()) {
            rclcpp::init(0, nullptr);
        }
    }

    static void TearDownTestSuite()
    {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }
};

TEST_F(ParameterValidationTest, reject_planned_trajectory_mode)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("trajectory_mode", "planned")
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            (void)node;
        },
        std::runtime_error);
}

TEST_F(ParameterValidationTest, reject_non_positive_publish_rate)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("publish_rate", 0.0)
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            (void)node;
        },
        std::runtime_error);
}

TEST_F(ParameterValidationTest, construct_with_default_parameters)
{
    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>();
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, allow_disabling_redundant_target_check)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("disable_redundant_target_check", true)
    });

    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, allow_deprecated_suppress_duplicate_target_stamp_parameter)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("suppress_duplicate_target_stamp", true)
    });

    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, allow_disabling_random_ik_seed_retry)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("enable_random_ik_seed_retry", false)
    });

    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, allow_enabling_publish_loop_with_auto_start)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("auto_start", true)
    });

    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, reject_empty_publish_loop_toggle_service)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("publish_loop_toggle_service", "")
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            (void)node;
        },
        std::runtime_error);
}

TEST_F(ParameterValidationTest, allow_disabling_jump_protection)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("enable_jump_protection", false)
    });

    EXPECT_NO_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            EXPECT_NE(node, nullptr);
        });
}

TEST_F(ParameterValidationTest, reject_negative_jump_protection_max_delta)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("jump_protection_max_delta", -0.1)
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            (void)node;
        },
        std::runtime_error);
}

TEST_F(ParameterValidationTest, reject_empty_jump_protection_toggle_topic)
{
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("jump_protection_toggle_topic", "")
    });

    EXPECT_THROW(
        {
            auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>(options);
            (void)node;
        },
        std::runtime_error);
}
