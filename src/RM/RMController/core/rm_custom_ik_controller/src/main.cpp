#include "rm_custom_ik_controller/rm_custom_ik_controller.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<rm_custom_ik_controller::RmCustomIkController>();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception & e) {
        RCLCPP_ERROR(
            rclcpp::get_logger("rm_custom_ik_controller_main"),
            "Fatal exception during startup/runtime: %s",
            e.what());
        rclcpp::shutdown();
        return 1;
    }
}
