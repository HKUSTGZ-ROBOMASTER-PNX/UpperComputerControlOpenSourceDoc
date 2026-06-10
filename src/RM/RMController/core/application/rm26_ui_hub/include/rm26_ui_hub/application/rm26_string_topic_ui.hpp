#ifndef RM26_STRING_TOPIC_UI_HPP
#define RM26_STRING_TOPIC_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "std_msgs/msg/string.hpp"

#include <memory>
#include <optional>
#include <string>

namespace rm26_ui_hub
{

const std::string DEFAULT_STRING_TOPIC_UI_SHAPE_NAME = "STR";

class StringTopicUI : public GeneralUiDrawer
{
public:
    explicit StringTopicUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    std::string text_topic_;
    ShapeName shape_name_{};
    int base_x_ = 0;
    int base_y_ = 0;
    int character_baise_x_ = 10;
    int character_baise_y_ = 10;
    int color_ = 1;
    int layer_ = 0;
    int width_ = 4;
    int font_size_ = 20;
    int max_text_length_ = 30;
    double time_out_s_ = 0.1;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr text_subscription_;
    rclcpp::TimerBase::SharedPtr render_timer_;

    std::optional<std::string> latest_text_;
    bool text_dirty_{false};

    void text_callback(const std_msgs::msg::String::SharedPtr msg);
    void render_timer_callback();
    void submit_text(const std::string & text);
    std::string sanitize_text(const std::string & text) const;
};

} // namespace rm26_ui_hub

#endif // RM26_STRING_TOPIC_UI_HPP
