#include "rm26_ui_hub/application/rm26_string_topic_ui.hpp"

#include <algorithm>

namespace rm26_ui_hub
{
namespace
{

constexpr int MAX_DRAW_SHAPE_TEXT_LENGTH = 30;

} // namespace

StringTopicUI::StringTopicUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("string_topic_ui", options)
{
    this->declare_parameter<std::string>("text_topic", "~/text");
    this->declare_parameter<std::string>("shape_name", DEFAULT_STRING_TOPIC_UI_SHAPE_NAME);
    this->declare_parameter<int>("base_x", base_x_);
    this->declare_parameter<int>("base_y", base_y_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<int>("color", color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<double>("time_out_s", time_out_s_);
    this->declare_parameter<int>("max_text_length", max_text_length_);

    std::string shape_name_str;
    this->get_parameter("text_topic", text_topic_);
    this->get_parameter("shape_name", shape_name_str);
    this->get_parameter("base_x", base_x_);
    this->get_parameter("base_y", base_y_);
    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("color", color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("time_out_s", time_out_s_);
    this->get_parameter("max_text_length", max_text_length_);

    if (shape_name_str.size() != 3) {
        RCLCPP_ERROR(this->get_logger(), "shape_name should be 3 characters long");
        throw std::runtime_error("shape_name should be 3 characters long");
    }
    if (max_text_length_ < 0) {
        RCLCPP_ERROR(this->get_logger(), "max_text_length should be non-negative");
        throw std::runtime_error("max_text_length should be non-negative");
    }
    if (max_text_length_ > MAX_DRAW_SHAPE_TEXT_LENGTH) {
        RCLCPP_ERROR(this->get_logger(), "max_text_length should be no greater than 30");
        throw std::runtime_error("max_text_length should be no greater than 30");
    }
    std::copy_n(shape_name_str.begin(), 3, shape_name_.begin());

    text_subscription_ = this->create_subscription<std_msgs::msg::String>(
        text_topic_,
        1,
        [this](const std_msgs::msg::String::SharedPtr msg) {
            text_callback(msg);
        });

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(time_out_s_, 0.01)));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "Text topic: %s", text_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Shape name: %s", shape_name_str.c_str());
    RCLCPP_INFO(this->get_logger(), "Base: (%d, %d)", base_x_, base_y_);
    RCLCPP_INFO(this->get_logger(), "Character baise: (%d, %d)", character_baise_x_,
        character_baise_y_);
    RCLCPP_INFO(this->get_logger(), "Color: %d", color_);
    RCLCPP_INFO(this->get_logger(), "Layer: %d", layer_);
    RCLCPP_INFO(this->get_logger(), "Width: %d, Font size: %d", width_, font_size_);
    RCLCPP_INFO(this->get_logger(), "Time out: %f", time_out_s_);
    RCLCPP_INFO(this->get_logger(), "Max text length: %d", max_text_length_);
}

void StringTopicUI::text_callback(const std_msgs::msg::String::SharedPtr msg)
{
    latest_text_ = msg->data;
    text_dirty_ = true;
}

void StringTopicUI::render_timer_callback()
{
    if (text_dirty_ && latest_text_.has_value()) {
        submit_text(*latest_text_);
        text_dirty_ = false;
    }
}

void StringTopicUI::submit_text(const std::string & text)
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name_;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color_);
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = sanitize_text(text);
    request->font_size = static_cast<uint16_t>(font_size_);
    request->start_x = static_cast<uint16_t>(base_x_ + character_baise_x_);
    request->start_y = static_cast<uint16_t>(base_y_ + character_baise_y_);
    request->width = static_cast<uint16_t>(width_);

    DrawRequestOptions options;
    options.auto_resolve_conflicts = false;
    options.on_complete = [this](const DrawShapeResult & result) {
            if (!result.success || !result.response.success) {
                RCLCPP_ERROR_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    1000,
                    "Failed to update string topic text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

std::string StringTopicUI::sanitize_text(const std::string & text) const
{
    return sanitizeTextForDrawShape(text, static_cast<size_t>(max_text_length_));
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::StringTopicUI)
