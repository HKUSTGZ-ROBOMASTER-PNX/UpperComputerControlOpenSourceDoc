#include "rm26_ui_hub/application/rm26_gripper_state_ui.hpp"

#include <algorithm>

namespace rm26_ui_hub
{

GripperStateUI::GripperStateUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("gripper_state_ui", options)
{
    this->declare_parameter<std::string>("state_topic", "~/state");
    this->declare_parameter<std::string>("shape_name", "GRP");
    this->declare_parameter<int>("base_x", base_x_);
    this->declare_parameter<int>("base_y", base_y_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<int>("color", color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<double>("time_out_s", time_out_s_);

    std::string shape_name_str;
    this->get_parameter("state_topic", state_topic_);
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

    if (shape_name_str.size() != 3) {
        RCLCPP_ERROR(this->get_logger(), "shape_name should be 3 characters long");
        throw std::runtime_error("shape_name should be 3 characters long");
    }
    std::copy_n(shape_name_str.begin(), 3, shape_name_.begin());

    state_subscription_ = this->create_subscription<std_msgs::msg::Int8>(
        state_topic_,
        1,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
            state_callback(msg);
        });

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(time_out_s_, 0.01)));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "State topic: %s", state_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Shape name: %s", shape_name_str.c_str());
    RCLCPP_INFO(this->get_logger(), "Base: (%d, %d)", base_x_, base_y_);
    RCLCPP_INFO(this->get_logger(), "Character baise: (%d, %d)", character_baise_x_,
        character_baise_y_);
    RCLCPP_INFO(this->get_logger(), "Color: %d", color_);
    RCLCPP_INFO(this->get_logger(), "Layer: %d", layer_);
    RCLCPP_INFO(this->get_logger(), "Width: %d, Font size: %d", width_, font_size_);
    RCLCPP_INFO(this->get_logger(), "Time out: %f", time_out_s_);
}

void GripperStateUI::state_callback(const std_msgs::msg::Int8::SharedPtr msg)
{
    latest_state_ = msg->data;
    state_dirty_ = true;
}

void GripperStateUI::render_timer_callback()
{
    if (state_dirty_ && latest_state_.has_value()) {
        submit_state_text();
        state_dirty_ = false;
    }
}

void GripperStateUI::submit_state_text()
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name_;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color_);
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = state_to_string(*latest_state_);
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
                    "Failed to update gripper state text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

const char * GripperStateUI::state_to_string(int8_t state)
{
    switch (state) {
    case 0:
        return "Opened";
    case 1:
        return "Opening";
    case 2:
        return "Closed";
    case 3:
        return "Closing";
    default:
        return "Unknown";
    }
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::GripperStateUI)
