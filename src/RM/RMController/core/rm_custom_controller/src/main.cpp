#include "rm_custom_controller/rm_custom_controller.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rm_custom_controller::RMCustomController>();
    try {
        rclcpp::spin(node);
    } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "Exception caught: %s", e.what());
    }
    rclcpp::shutdown();
    return 0;
}
