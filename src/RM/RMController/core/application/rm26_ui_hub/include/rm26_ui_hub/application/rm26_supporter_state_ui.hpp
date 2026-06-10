#ifndef RM26_SUPPORTER_STATE_UI_HPP
#define RM26_SUPPORTER_STATE_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "std_msgs/msg/int8.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace rm26_ui_hub
{

const ShapeName LEFT_ZERO_SHAPE_NAME = {'L', 'S', 'Z'};
const ShapeName LEFT_MOTION_SHAPE_NAME = {'L', 'S', 'M'};
const ShapeName RIGHT_ZERO_SHAPE_NAME = {'R', 'S', 'Z'};
const ShapeName RIGHT_MOTION_SHAPE_NAME = {'R', 'S', 'M'};
const std::string DEFAULT_LEFT_SUPPORTER_SHAPE_NAME = "LSP";
const std::string DEFAULT_RIGHT_SUPPORTER_SHAPE_NAME = "RSP";

class SupporterStateUI : public GeneralUiDrawer
{
public:
    explicit SupporterStateUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    struct SupporterDisplayState
    {
        std::optional<int8_t> zero_state;
        std::optional<int8_t> motion_state;
        std::string rendered_text;
        int rendered_color{0};
        bool dirty{false};
        bool has_rendered{false};
    };

    struct DrawSnapshot
    {
        ShapeName shape_name{};
        std::string text;
        int base_x{0};
        int base_y{0};
        int color{0};
        bool should_draw{false};
    };

    std::string left_zero_topic_;
    std::string left_state_topic_;
    std::string right_zero_topic_;
    std::string right_state_topic_;

    ShapeName left_shape_name_{};
    ShapeName right_shape_name_{};
    int left_base_x_ = 0;
    int left_base_y_ = 0;
    int right_base_x_ = 200;
    int right_base_y_ = 0;

    int left_zero_color_ = 3;
    int left_motion_color_ = 2;
    int right_zero_color_ = 3;
    int right_motion_color_ = 2;

    int width_ = 4;
    int font_size_ = 20;
    int layer_ = 0;
    int character_baise_x_ = 10;
    int character_baise_y_ = 10;
    double time_out_s_ = 0.1;
    int subscription_queue_size_ = 1;

    std::string left_prefix_ = "L:";
    std::string right_prefix_ = "R:";
    std::string unknown_text_ = "Unknown";
    std::string zero_failed_text_ = "Zero Failed";
    std::string zeroing_text_ = "Zeroing";
    std::string zeroed_text_ = "Zeroed";
    std::string unzeroed_text_ = "Unzeroed";
    std::string stopped_text_ = "Stopped";
    std::string holding_text_ = "Holding";
    std::string rising_text_ = "Rising";
    std::string downing_text_ = "Downing";
    std::string direct_effort_text_ = "Direct Effort";
    std::string motion_zeroing_text_ = "Zeroing";
    std::string error_text_ = "Error";

    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr left_zero_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr left_state_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr right_zero_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr right_state_subscription_;
    rclcpp::TimerBase::SharedPtr render_timer_;

    std::mutex state_mutex_;
    SupporterDisplayState left_state_;
    SupporterDisplayState right_state_;

    void left_zero_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void left_state_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void right_zero_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void right_state_callback(const std_msgs::msg::Int8::SharedPtr msg);
    void render_timer_callback();

    void submit_state_text(
        const ShapeName & shape_name,
        const std::string & text,
        int base_x,
        int base_y,
        int color);

    void update_supporter_text(
        SupporterDisplayState & state,
        const std::string & prefix);
    DrawSnapshot make_draw_snapshot(
        SupporterDisplayState & state,
        const ShapeName & shape_name,
        int base_x,
        int base_y);
    std::string build_supporter_text(
        const SupporterDisplayState & state,
        const std::string & prefix) const;
    int select_supporter_color(
        const SupporterDisplayState & state,
        int zero_color,
        int motion_color) const;
    bool should_show_zero_state(const SupporterDisplayState & state) const;

    const std::string & zero_state_to_string(int8_t state) const;
    const std::string & motion_mode_to_string(int8_t mode) const;
};

} // namespace rm26_ui_hub

#endif // RM26_SUPPORTER_STATE_UI_HPP
