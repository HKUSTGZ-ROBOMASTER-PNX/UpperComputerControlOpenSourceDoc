#ifndef KEYBOARD_FRAME_SENDER__KEYBOARD_FRAME_SENDER_HPP_
#define KEYBOARD_FRAME_SENDER__KEYBOARD_FRAME_SENDER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <atomic>
#include <thread>
#include <mutex>
#include <termios.h>
#include <unistd.h>

namespace keyboard_frame_sender {

class KeyboardFrameSender : public rclcpp::Node {
public:
    KeyboardFrameSender();
    ~KeyboardFrameSender();

private:
    // 参数
    std::string base_frame_;
    std::string target_frame_;
    std::string final_frame_;
    std::string pose_topic_;
    double translation_step_;
    double rotation_step_;
    double publish_rate_;
    double init_x_;
    double init_y_;
    double init_z_;
    double init_roll_;
    double init_pitch_;
    double init_yaw_;
    
    // 状态变量 (相对于 base_frame 的平移)
    std::atomic<double> x_{0.0};
    std::atomic<double> y_{0.0};
    std::atomic<double> z_{0.0};
    
    // 旋转状态 (用四元数表示，相对于 base_frame)
    tf2::Quaternion current_rotation_;
    std::mutex rotation_mutex_;
    
    // ROS2 组件
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    
    // 键盘输入线程
    std::thread keyboard_thread_;
    std::atomic<bool> running_{true};
    std::atomic<bool> sending_enabled_{true};  // 控制是否发送
    
    // 终端设置
    struct termios original_termios_;
    
    // 方法
    void init_parameters();
    void setup_publishers();
    void keyboard_listener();
    void publish_frame();
    void restore_terminal();
    void set_terminal_raw_mode();
    char get_key();
    void print_instructions();
    void print_current_state();
};

} // namespace keyboard_frame_sender

#endif // KEYBOARD_FRAME_SENDER__KEYBOARD_FRAME_SENDER_HPP_
