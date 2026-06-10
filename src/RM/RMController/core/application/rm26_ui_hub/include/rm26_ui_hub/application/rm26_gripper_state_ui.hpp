#ifndef RM26_GRIPPER_STATE_UI_HPP
#define RM26_GRIPPER_STATE_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "std_msgs/msg/int8.hpp"

#include <memory>
#include <optional>
#include <string>

namespace rm26_ui_hub
{

const ShapeName DEFAULT_GRIPPER_STATE_UI_SHAPE_NAME = {'G', 'R', 'P'};

class GripperStateUI : public GeneralUiDrawer
{
public:
    explicit GripperStateUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    std::string state_topic_;
    ShapeName shape_name_{};
    int base_x_ = 0;
    int base_y_ = 0;
    int character_baise_x_ = 10;
    int character_baise_y_ = 10;
    int color_ = 1;
    int layer_ = 0;
    int width_ = 4;
    int font_size_ = 20;
    double time_out_s_ = 0.1;

    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr state_subscription_;
    rclcpp::TimerBase::SharedPtr render_timer_;

    std::optional<int8_t> latest_state_;
    bool state_dirty_{false};

    void state_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void render_timer_callback();
    void submit_state_text();

    static const char * state_to_string(int8_t state);
};

} // namespace rm26_ui_hub

#endif // RM26_GRIPPER_STATE_UI_HPP
