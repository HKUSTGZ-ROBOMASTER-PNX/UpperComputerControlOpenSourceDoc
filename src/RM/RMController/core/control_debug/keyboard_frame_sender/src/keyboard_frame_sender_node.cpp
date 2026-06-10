#include "keyboard_frame_sender/keyboard_frame_sender.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    auto node = std::make_shared<keyboard_frame_sender::KeyboardFrameSender>();
    
    rclcpp::spin(node);
    
    rclcpp::shutdown();
    return 0;
}
