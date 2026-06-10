#include "tf2_target_frame_sender/tf2_target_frame_sender.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<tf2_target_frame_sender::Tf2TargetFrameSender>();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception & e) {
        RCLCPP_ERROR(
            rclcpp::get_logger("tf2_target_frame_sender_node"),
            "Fatal exception: %s",
            e.what());
        rclcpp::shutdown();
        return 1;
    }
}
