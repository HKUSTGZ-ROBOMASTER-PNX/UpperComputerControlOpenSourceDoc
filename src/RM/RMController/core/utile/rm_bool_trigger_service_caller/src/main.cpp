// Copyright 2026 pnx
// Licensed under the MIT License.

#include "rm_bool_trigger_service_caller/rm_bool_trigger_service_caller.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<rm_bool_trigger_service_caller::RmBoolTriggerServiceCaller>();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception & e) {
        RCLCPP_ERROR(
            rclcpp::get_logger("rm_bool_trigger_service_caller_main"),
            "Fatal exception during startup/runtime: %s",
            e.what());
        rclcpp::shutdown();
        return 1;
    }
}
