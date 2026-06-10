#include "rm26_ui_hub/application/rm26_supporter_state_ui.hpp"

#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace rm26_ui_hub
{
namespace
{

void stringToShapeName(
    const std::string & shape_name_str,
    const std::string & parameter_name,
    ShapeName & shape_name)
{
    if (shape_name_str.size() != 3) {
        throw std::runtime_error(parameter_name + " should be 3 characters long");
    }
    std::copy_n(shape_name_str.begin(), 3, shape_name.begin());
}

} // namespace

SupporterStateUI::SupporterStateUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("supporter_state_ui", options)
{
    this->declare_parameter<std::string>(
        "left_zero_topic",
        "/left_supporter_controller/is_zero");
    this->declare_parameter<std::string>(
        "left_state_topic",
        "/left_supporter_controller/state");
    this->declare_parameter<std::string>(
        "right_zero_topic",
        "/right_supporter_controller/is_zero");
    this->declare_parameter<std::string>(
        "right_state_topic",
        "/right_supporter_controller/state");

    this->declare_parameter<std::string>("left_shape_name", DEFAULT_LEFT_SUPPORTER_SHAPE_NAME);
    this->declare_parameter<std::string>("right_shape_name", DEFAULT_RIGHT_SUPPORTER_SHAPE_NAME);
    this->declare_parameter<int>("left_base_x", left_base_x_);
    this->declare_parameter<int>("left_base_y", left_base_y_);
    this->declare_parameter<int>("right_base_x", right_base_x_);
    this->declare_parameter<int>("right_base_y", right_base_y_);

    this->declare_parameter<int>("left_zero_color", left_zero_color_);
    this->declare_parameter<int>("left_motion_color", left_motion_color_);
    this->declare_parameter<int>("right_zero_color", right_zero_color_);
    this->declare_parameter<int>("right_motion_color", right_motion_color_);

    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<double>("time_out_s", time_out_s_);
    this->declare_parameter<int>("subscription_queue_size", subscription_queue_size_);

    this->declare_parameter<std::string>("left_prefix", left_prefix_);
    this->declare_parameter<std::string>("right_prefix", right_prefix_);
    this->declare_parameter<std::string>("unknown_text", unknown_text_);
    this->declare_parameter<std::string>("zero_failed_text", zero_failed_text_);
    this->declare_parameter<std::string>("zeroing_text", zeroing_text_);
    this->declare_parameter<std::string>("zeroed_text", zeroed_text_);
    this->declare_parameter<std::string>("unzeroed_text", unzeroed_text_);
    this->declare_parameter<std::string>("stopped_text", stopped_text_);
    this->declare_parameter<std::string>("holding_text", holding_text_);
    this->declare_parameter<std::string>("rising_text", rising_text_);
    this->declare_parameter<std::string>("downing_text", downing_text_);
    this->declare_parameter<std::string>("direct_effort_text", direct_effort_text_);
    this->declare_parameter<std::string>("motion_zeroing_text", motion_zeroing_text_);
    this->declare_parameter<std::string>("error_text", error_text_);

    this->get_parameter("left_zero_topic", left_zero_topic_);
    this->get_parameter("left_state_topic", left_state_topic_);
    this->get_parameter("right_zero_topic", right_zero_topic_);
    this->get_parameter("right_state_topic", right_state_topic_);

    std::string left_shape_name;
    std::string right_shape_name;
    this->get_parameter("left_shape_name", left_shape_name);
    this->get_parameter("right_shape_name", right_shape_name);
    stringToShapeName(left_shape_name, "left_shape_name", left_shape_name_);
    stringToShapeName(right_shape_name, "right_shape_name", right_shape_name_);
    this->get_parameter("left_base_x", left_base_x_);
    this->get_parameter("left_base_y", left_base_y_);
    this->get_parameter("right_base_x", right_base_x_);
    this->get_parameter("right_base_y", right_base_y_);

    this->get_parameter("left_zero_color", left_zero_color_);
    this->get_parameter("left_motion_color", left_motion_color_);
    this->get_parameter("right_zero_color", right_zero_color_);
    this->get_parameter("right_motion_color", right_motion_color_);

    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("layer", layer_);
    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("time_out_s", time_out_s_);
    this->get_parameter("subscription_queue_size", subscription_queue_size_);

    this->get_parameter("left_prefix", left_prefix_);
    this->get_parameter("right_prefix", right_prefix_);
    this->get_parameter("unknown_text", unknown_text_);
    this->get_parameter("zero_failed_text", zero_failed_text_);
    this->get_parameter("zeroing_text", zeroing_text_);
    this->get_parameter("zeroed_text", zeroed_text_);
    this->get_parameter("unzeroed_text", unzeroed_text_);
    this->get_parameter("stopped_text", stopped_text_);
    this->get_parameter("holding_text", holding_text_);
    this->get_parameter("rising_text", rising_text_);
    this->get_parameter("downing_text", downing_text_);
    this->get_parameter("direct_effort_text", direct_effort_text_);
    this->get_parameter("motion_zeroing_text", motion_zeroing_text_);
    this->get_parameter("error_text", error_text_);

    left_zero_subscription_ = this->create_subscription<std_msgs::msg::Int8>(
        left_zero_topic_, subscription_queue_size_,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
            left_zero_callback(msg);
        });
    left_state_subscription_ = this->create_subscription<std_msgs::msg::Int8>(
        left_state_topic_, subscription_queue_size_,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
            left_state_callback(msg);
        });
    right_zero_subscription_ = this->create_subscription<std_msgs::msg::Int8>(
        right_zero_topic_, subscription_queue_size_,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
            right_zero_callback(msg);
        });
    right_state_subscription_ = this->create_subscription<std_msgs::msg::Int8>(
        right_state_topic_, subscription_queue_size_,
        [this](const std_msgs::msg::Int8::SharedPtr msg) {
            right_state_callback(msg);
        });

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(time_out_s_, 0.01)));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "Left zero topic: %s", left_zero_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Left state topic: %s", left_state_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Right zero topic: %s", right_zero_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Right state topic: %s", right_state_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Left base: (%d, %d)", left_base_x_, left_base_y_);
    RCLCPP_INFO(this->get_logger(), "Right base: (%d, %d)", right_base_x_, right_base_y_);
    RCLCPP_INFO(this->get_logger(), "Left zero color: %d, Left motion color: %d",
        left_zero_color_, left_motion_color_);
    RCLCPP_INFO(this->get_logger(), "Right zero color: %d, Right motion color: %d",
        right_zero_color_, right_motion_color_);
    RCLCPP_INFO(this->get_logger(), "Width: %d, Font size: %d", width_, font_size_);
    RCLCPP_INFO(this->get_logger(), "Layer: %d", layer_);
    RCLCPP_INFO(this->get_logger(), "Character baise: (%d, %d)", character_baise_x_,
        character_baise_y_);
    RCLCPP_INFO(this->get_logger(), "Time out: %f", time_out_s_);
}

void SupporterStateUI::left_zero_callback(const std_msgs::msg::Int8::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_state_.zero_state = msg->data;
    update_supporter_text(left_state_, left_prefix_);
}

void SupporterStateUI::left_state_callback(const std_msgs::msg::Int8::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_state_.motion_state = msg->data;
    update_supporter_text(left_state_, left_prefix_);
}

void SupporterStateUI::right_zero_callback(const std_msgs::msg::Int8::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    right_state_.zero_state = msg->data;
    update_supporter_text(right_state_, right_prefix_);
}

void SupporterStateUI::right_state_callback(const std_msgs::msg::Int8::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    right_state_.motion_state = msg->data;
    update_supporter_text(right_state_, right_prefix_);
}

void SupporterStateUI::render_timer_callback()
{
    DrawSnapshot left_snapshot;
    DrawSnapshot right_snapshot;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        left_snapshot = make_draw_snapshot(
            left_state_,
            left_shape_name_,
            left_base_x_,
            left_base_y_);
        right_snapshot = make_draw_snapshot(
            right_state_,
            right_shape_name_,
            right_base_x_,
            right_base_y_);
    }

    if (left_snapshot.should_draw) {
        submit_state_text(
            left_snapshot.shape_name,
            left_snapshot.text,
            left_snapshot.base_x,
            left_snapshot.base_y,
            left_snapshot.color);
    }

    if (right_snapshot.should_draw) {
        submit_state_text(
            right_snapshot.shape_name,
            right_snapshot.text,
            right_snapshot.base_x,
            right_snapshot.base_y,
            right_snapshot.color);
    }
}

void SupporterStateUI::submit_state_text(
    const ShapeName & shape_name,
    const std::string & text,
    int base_x,
    int base_y,
    int color)
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color);
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = text;
    request->font_size = static_cast<uint16_t>(font_size_);
    request->start_x = static_cast<uint16_t>(base_x + character_baise_x_);
    request->start_y = static_cast<uint16_t>(base_y + character_baise_y_);
    request->width = static_cast<uint16_t>(width_);

    DrawRequestOptions options;
    options.auto_resolve_conflicts = false;
    options.on_complete = [this](const DrawShapeResult & result) {
            if (!result.success || !result.response.success) {
                RCLCPP_ERROR_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    1000,
                    "Failed to update supporter state text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

void SupporterStateUI::update_supporter_text(
    SupporterDisplayState & state,
    const std::string & prefix)
{
    state.rendered_text = build_supporter_text(state, prefix);
    state.rendered_color = (&state == &left_state_) ?
        select_supporter_color(state, left_zero_color_, left_motion_color_) :
        select_supporter_color(state, right_zero_color_, right_motion_color_);
    state.has_rendered = true;
    state.dirty = true;
}

SupporterStateUI::DrawSnapshot SupporterStateUI::make_draw_snapshot(
    SupporterDisplayState & state,
    const ShapeName & shape_name,
    int base_x,
    int base_y)
{
    DrawSnapshot snapshot;
    if (!state.dirty || !state.has_rendered) {
        return snapshot;
    }

    snapshot.shape_name = shape_name;
    snapshot.text = state.rendered_text;
    snapshot.base_x = base_x;
    snapshot.base_y = base_y;
    snapshot.color = state.rendered_color;
    snapshot.should_draw = true;
    state.dirty = false;
    return snapshot;
}

std::string SupporterStateUI::build_supporter_text(
    const SupporterDisplayState & state,
    const std::string & prefix) const
{
    if (!state.zero_state.has_value()) {
        return prefix + unknown_text_;
    }

    if (should_show_zero_state(state)) {
        return prefix + zero_state_to_string(*state.zero_state);
    }

    if (state.motion_state.has_value()) {
        return prefix + motion_mode_to_string(*state.motion_state);
    }

    return prefix + unknown_text_;
}

int SupporterStateUI::select_supporter_color(
    const SupporterDisplayState & state,
    int zero_color,
    int motion_color) const
{
    return should_show_zero_state(state) ? zero_color : motion_color;
}

bool SupporterStateUI::should_show_zero_state(const SupporterDisplayState & state) const
{
    return state.zero_state.has_value() && *state.zero_state != 1;
}

const std::string & SupporterStateUI::zero_state_to_string(int8_t state) const
{
    switch (state) {
    case -1:
        return zero_failed_text_;
    case 0:
        return zeroing_text_;
    case 1:
        return zeroed_text_;
    case 2:
        return unzeroed_text_;
    default:
        return unknown_text_;
    }
}

const std::string & SupporterStateUI::motion_mode_to_string(int8_t mode) const
{
    switch (mode) {
    case 0:
        return stopped_text_;
    case 1:
        return holding_text_;
    case 2:
        return rising_text_;
    case 3:
        return downing_text_;
    case 4:
        return direct_effort_text_;
    case 5:
        return motion_zeroing_text_;
    case 6:
        return error_text_;
    default:
        return unknown_text_;
    }
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::SupporterStateUI)
