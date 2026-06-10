#include "keyboard_frame_sender/keyboard_frame_sender.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <cmath>

namespace keyboard_frame_sender {

KeyboardFrameSender::KeyboardFrameSender() 
    : Node("keyboard_frame_sender") {
    
    init_parameters();
    
    // 使用初始位姿参数初始化状态
    x_ = init_x_;
    y_ = init_y_;
    z_ = init_z_;
    current_rotation_.setRPY(init_roll_, init_pitch_, init_yaw_);
    
    setup_publishers();
    set_terminal_raw_mode();
    print_instructions();
    
    // 启动键盘监听线程
    keyboard_thread_ = std::thread(&KeyboardFrameSender::keyboard_listener, this);
    
    RCLCPP_INFO(this->get_logger(), "KeyboardFrameSender initialized");
    RCLCPP_INFO(this->get_logger(), "Base frame: %s", base_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "Target frame: %s (translation only)", target_frame_.c_str());
    RCLCPP_INFO(this->get_logger(), "Final frame: %s (translation + rotation)", final_frame_.c_str());
}

KeyboardFrameSender::~KeyboardFrameSender() {
    running_ = false;
    if (keyboard_thread_.joinable()) {
        keyboard_thread_.join();
    }
    restore_terminal();
}

void KeyboardFrameSender::init_parameters() {
    this->declare_parameter<std::string>("base_frame", "base_link");
    this->declare_parameter<std::string>("target_frame", "target_frame");
    this->declare_parameter<std::string>("final_frame", "final_frame");
    this->declare_parameter<std::string>("pose_topic", "/servo_node/pose_target_cmds");
    this->declare_parameter<double>("translation_step", 0.01);
    this->declare_parameter<double>("rotation_step", 0.05);
    this->declare_parameter<double>("publish_rate", 50.0);
    this->declare_parameter<double>("init_x", 0.0);
    this->declare_parameter<double>("init_y", 0.0);
    this->declare_parameter<double>("init_z", 0.0);
    this->declare_parameter<double>("init_roll", 0.0);
    this->declare_parameter<double>("init_pitch", 0.0);
    this->declare_parameter<double>("init_yaw", 0.0);
    
    this->get_parameter("base_frame", base_frame_);
    this->get_parameter("pose_topic", pose_topic_);
    this->get_parameter("target_frame", target_frame_);
    this->get_parameter("final_frame", final_frame_);
    this->get_parameter("translation_step", translation_step_);
    this->get_parameter("rotation_step", rotation_step_);
    this->get_parameter("publish_rate", publish_rate_);
    this->get_parameter("init_x", init_x_);
    this->get_parameter("init_y", init_y_);
    this->get_parameter("init_z", init_z_);
    this->get_parameter("init_roll", init_roll_);
    this->get_parameter("init_pitch", init_pitch_);
    this->get_parameter("init_yaw", init_yaw_);
}

void KeyboardFrameSender::setup_publishers() {
    pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        pose_topic_, 10);
    
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    
    auto period = std::chrono::duration<double>(1.0 / publish_rate_);
    publish_timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&KeyboardFrameSender::publish_frame, this));
}

void KeyboardFrameSender::set_terminal_raw_mode() {
    tcgetattr(STDIN_FILENO, &original_termios_);
    struct termios raw = original_termios_;
    raw.c_lflag &= ~(ECHO | ICANON);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
}

void KeyboardFrameSender::restore_terminal() {
    tcsetattr(STDIN_FILENO, TCSANOW, &original_termios_);
}

char KeyboardFrameSender::get_key() {
    char c = 0;
    if (read(STDIN_FILENO, &c, 1) == 1) {
        return c;
    }
    return 0;
}

void KeyboardFrameSender::print_instructions() {
    std::cout << "\n========================================\n";
    std::cout << "Keyboard Frame Control\n";
    std::cout << "========================================\n";
    std::cout << "Translation (relative to base_frame):\n";
    std::cout << "  W/S: +X / -X\n";
    std::cout << "  A/D: +Y / -Y\n";
    std::cout << "  Q/E: +Z / -Z\n";
    std::cout << "\n";
    std::cout << "Rotation (relative to target_frame):\n";
    std::cout << "  U/J: +Roll  / -Roll\n";
    std::cout << "  I/K: +Pitch / -Pitch\n";
    std::cout << "  H/N: +Yaw   / -Yaw\n";
    std::cout << "\n";
    std::cout << "  R: Reset to origin\n";
    std::cout << "  P: Print current state\n";
    std::cout << "  Space: Toggle publish (on/off)\n";
    std::cout << "  Ctrl+C: Quit\n";
    std::cout << "========================================\n\n";
}

void KeyboardFrameSender::print_current_state() {
    std::cout << "\n--- Current State ---\n";
    std::cout << "Position (m): x=" << x_.load() 
              << ", y=" << y_.load() 
              << ", z=" << z_.load() << "\n";
    
    std::lock_guard<std::mutex> lock(rotation_mutex_);
    double roll, pitch, yaw;
    tf2::Matrix3x3(current_rotation_).getRPY(roll, pitch, yaw);
    std::cout << "Rotation (rad): roll=" << roll
              << ", pitch=" << pitch
              << ", yaw=" << yaw << "\n";
    std::cout << "Quaternion: x=" << current_rotation_.x()
              << ", y=" << current_rotation_.y()
              << ", z=" << current_rotation_.z()
              << ", w=" << current_rotation_.w() << "\n";
    std::cout << "--------------------\n\n";
}

void KeyboardFrameSender::keyboard_listener() {
    while (running_ && rclcpp::ok()) {
        char key = get_key();
        
        if (key != 0) {
            switch (key) {
                // Translation controls (relative to base_frame)
                case 'w': case 'W':
                    x_ = x_.load() + translation_step_;
                    break;
                case 's': case 'S':
                    x_ = x_.load() - translation_step_;
                    break;
                case 'a': case 'A':
                    y_ = y_.load() + translation_step_;
                    break;
                case 'd': case 'D':
                    y_ = y_.load() - translation_step_;
                    break;
                case 'q': case 'Q':
                    z_ = z_.load() + translation_step_;
                    break;
                case 'e': case 'E':
                    z_ = z_.load() - translation_step_;
                    break;
                
                // Rotation controls (relative to final_frame's local coordinate)
                case 'u': case 'U': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(rotation_step_, 0, 0);  // 本地 X 轴旋转
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                case 'j': case 'J': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(-rotation_step_, 0, 0);
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                case 'i': case 'I': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(0, rotation_step_, 0);  // 本地 Y 轴旋转
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                case 'k': case 'K': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(0, -rotation_step_, 0);
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                case 'h': case 'H': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(0, 0, rotation_step_);  // 本地 Z 轴旋转
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                case 'n': case 'N': {
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    tf2::Quaternion delta;
                    delta.setRPY(0, 0, -rotation_step_);
                    current_rotation_ = current_rotation_ * delta;
                    current_rotation_.normalize();
                    break;
                }
                
                // Reset
                case 'r': case 'R': {
                    x_ = init_x_;
                    y_ = init_y_;
                    z_ = init_z_;
                    std::lock_guard<std::mutex> lock(rotation_mutex_);
                    current_rotation_.setRPY(init_roll_, init_pitch_, init_yaw_);
                    std::cout << "Reset to initial pose\n";
                    break;
                }
                
                // Print state
                case 'p': case 'P':
                    print_current_state();
                    break;
                
                // Toggle sending
                case ' ':
                    sending_enabled_ = !sending_enabled_;
                    std::cout << "\nPublish: " << (sending_enabled_ ? "ON" : "OFF") << "\n";
                    break;
                
                case 3: // Ctrl+C
                    running_ = false;
                    break;
            }
        }
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void KeyboardFrameSender::publish_frame() {
    // 检查是否启用发送
    if (!sending_enabled_) {
        return;
    }
    
    auto now = this->get_clock()->now();
    
    // 读取当前状态
    double x = x_.load();
    double y = y_.load();
    double z = z_.load();
    
    tf2::Quaternion rotation_quat;
    {
        std::lock_guard<std::mutex> lock(rotation_mutex_);
        rotation_quat = current_rotation_;
    }
    
    // 第一步：基于 base_frame 的平移得到 target_frame 位置（只有平移，无旋转）
    tf2::Transform translation_transform;
    translation_transform.setOrigin(tf2::Vector3(x, y, z));
    translation_transform.setRotation(tf2::Quaternion(0, 0, 0, 1)); // 无旋转
    
    // 发布 target_frame (base_frame -> target_frame：只有平移)
    geometry_msgs::msg::TransformStamped target_transform_msg;
    target_transform_msg.header.stamp = now;
    target_transform_msg.header.frame_id = base_frame_;
    target_transform_msg.child_frame_id = target_frame_;
    
    target_transform_msg.transform.translation.x = x;
    target_transform_msg.transform.translation.y = y;
    target_transform_msg.transform.translation.z = z;
    
    target_transform_msg.transform.rotation.x = 0;
    target_transform_msg.transform.rotation.y = 0;
    target_transform_msg.transform.rotation.z = 0;
    target_transform_msg.transform.rotation.w = 1;
    
    tf_broadcaster_->sendTransform(target_transform_msg);
    
    // 第二步：组合平移和旋转（旋转是在本地坐标系累积的）
    tf2::Transform final_transform;
    final_transform.setOrigin(translation_transform.getOrigin());
    final_transform.setRotation(rotation_quat);
    
    // 发布 final_frame (base_frame -> final_frame：平移 + 旋转)
    geometry_msgs::msg::TransformStamped final_transform_msg;
    final_transform_msg.header.stamp = now;
    final_transform_msg.header.frame_id = base_frame_;
    final_transform_msg.child_frame_id = final_frame_;
    
    final_transform_msg.transform.translation.x = final_transform.getOrigin().x();
    final_transform_msg.transform.translation.y = final_transform.getOrigin().y();
    final_transform_msg.transform.translation.z = final_transform.getOrigin().z();
    
    final_transform_msg.transform.rotation.x = final_transform.getRotation().x();
    final_transform_msg.transform.rotation.y = final_transform.getRotation().y();
    final_transform_msg.transform.rotation.z = final_transform.getRotation().z();
    final_transform_msg.transform.rotation.w = final_transform.getRotation().w();
    
    tf_broadcaster_->sendTransform(final_transform_msg);
    
    // 发布 Pose
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now;
    pose_msg.header.frame_id = base_frame_;
    
    pose_msg.pose.position.x = final_transform.getOrigin().x();
    pose_msg.pose.position.y = final_transform.getOrigin().y();
    pose_msg.pose.position.z = final_transform.getOrigin().z();
    
    pose_msg.pose.orientation.x = final_transform.getRotation().x();
    pose_msg.pose.orientation.y = final_transform.getRotation().y();
    pose_msg.pose.orientation.z = final_transform.getRotation().z();
    pose_msg.pose.orientation.w = final_transform.getRotation().w();
    
    pose_publisher_->publish(pose_msg);
}

} // namespace keyboard_frame_sender
