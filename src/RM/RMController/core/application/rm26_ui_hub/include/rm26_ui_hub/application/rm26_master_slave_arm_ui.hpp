#ifndef RM26_MASTER_SLAVE_ARM_UI_HPP
#define RM26_MASTER_SLAVE_ARM_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace rm26_ui_hub
{

const std::vector<std::string> DEFAULT_MASTER_JOINT_NAMES = {
    "j0",
    "j1",
    "j2",
    "j3",
    "j4",
    "j5",
    "j6",
};

const std::vector<std::string> DEFAULT_SLAVE_JOINT_NAMES = {
    "j0",
    "j1",
    "j2",
    "j3",
    "j4",
    "end_differential_controller/j5",
    "end_differential_controller/j6",
};

const std::vector<double> ZERO_POINT_JOINT_POSITIONS_IN_RAND = {
    0.0, 0.4, 0.4, 0.0, 0.0, 0.0, 0.0
};

const std::vector<double> LINK_LENGTHS = {
    0.275, 0.35, 0.135, 0.0, 0.0, 0.0, 0.126
};

const std::vector<std::string> SLAVE_SHAPE_NAMES = {
    "RS0",
    "RS1",
    "RS2",
    "RS3",
    "RS4",
    "RS5",
    "RS6",
};

const std::vector<std::string> MASTER_SHAPE_NAMES = {
    "RM0",
    "RM1",
    "RM2",
    "RM3",
    "RM4",
    "RM5",
    "RM6",
};

const std::string FOLLOWING_STATUS_SHAPE_NAME = "AFS";

const int ARM_JOINT_NUM = 7;

class MasterSlaveArmUI : public GeneralUiDrawer
{
public:
    explicit MasterSlaveArmUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    using JointPositions = std::array<double, ARM_JOINT_NUM>;

    std::string master_arm_joint_state_topic_;
    std::string slave_arm_joint_state_topic_;
    std::string following_service_status_topic_;
    std::array<std::string, ARM_JOINT_NUM> slave_joint_names_;
    std::array<std::string, ARM_JOINT_NUM> master_joint_names_;
    std::array<ShapeName, ARM_JOINT_NUM> slave_shape_names_;
    std::array<ShapeName, ARM_JOINT_NUM> master_shape_names_;
    std::array<double, ARM_JOINT_NUM> link_lengths_;
    std::array<double, ARM_JOINT_NUM> zero_point_joint_positions_;
    std::unordered_map<std::string, uint32_t> slave_name_pos_map_;
    std::unordered_map<std::string, uint32_t> master_name_pos_map_;
    ShapeName following_status_shape_name_;
    int base_x_ = 0;
    int base_y_ = 0;
    int character_baise_x_ = 10;
    int character_baise_y_ = 10;
    int slave_color_ = 1;
    int master_color_ = 2;
    int layer_ = 0;
    int width_ = 4;
    int font_size_ = 20;
    int no_following_color_ = 3;
    int following_color_ = 4;
    double circle_radius_ = 10.0;
    double time_out_s_ = 0.1;
    double arc_full_angle_in_degree_ = 60.0;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr master_arm_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr slave_arm_subscription_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr following_service_status_subscription_;
    rclcpp::TimerBase::SharedPtr render_timer_;

    std::optional<JointPositions> latest_master_joint_positions_;
    std::optional<JointPositions> latest_slave_joint_positions_;
    std::optional<bool> latest_following_status_;
    bool master_dirty_{false};
    bool slave_dirty_{false};
    bool following_dirty_{false};

    void master_arm_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void slave_arm_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
    void following_service_status_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void render_timer_callback();

    std::optional<JointPositions> parse_joint_positions(
        const sensor_msgs::msg::JointState::SharedPtr & msg,
        const std::unordered_map<std::string, uint32_t> & name_pos_map,
        const std::array<std::string, ARM_JOINT_NUM> & expected_joint_names) const;

    void submit_following_status(bool following);
    void draw_arm(
        const JointPositions & joint_positions,
        const std::array<ShapeName, ARM_JOINT_NUM> & shape_names,
        int color);

    double cal_start_angle(const double & joint_angle_in_rad);
    double cal_end_angle(const double & joint_angle_in_rad);
};

} // namespace rm26_ui_hub

#endif // RM26_MASTER_SLAVE_ARM_UI_HPP
