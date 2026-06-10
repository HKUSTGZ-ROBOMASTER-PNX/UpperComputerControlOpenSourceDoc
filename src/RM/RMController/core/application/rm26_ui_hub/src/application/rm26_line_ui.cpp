#include "rm26_ui_hub/application/rm26_line_ui.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm26_ui_hub
{
namespace
{

constexpr int MAX_LAYER = 9;
constexpr int MAX_COLOR = 8;
constexpr int MAX_10_BIT_VALUE = 1023;
constexpr int MAX_11_BIT_VALUE = 2047;

void stringToShapeName(
    const std::string & shape_name_str,
    const rclcpp::Logger & logger,
    ShapeName & shape_name)
{
    if (shape_name_str.size() != 3) {
        RCLCPP_ERROR(logger, "shape_name should be 3 characters long");
        throw std::runtime_error("shape_name should be 3 characters long");
    }
    std::copy_n(shape_name_str.begin(), 3, shape_name.begin());
}

void validateFinite(double value, const std::string & parameter_name)
{
    if (!std::isfinite(value)) {
        throw std::runtime_error(parameter_name + " should be finite");
    }
}

void validateNonNegative(double value, const std::string & parameter_name)
{
    if (value < 0.0) {
        throw std::runtime_error(parameter_name + " should be non-negative");
    }
}

void validateNonNegative(int value, const std::string & parameter_name)
{
    if (value < 0) {
        throw std::runtime_error(parameter_name + " should be non-negative");
    }
}

void validateMax(int value, int max_value, const std::string & parameter_name)
{
    if (value > max_value) {
        throw std::runtime_error(
                  parameter_name + " should be no greater than " + std::to_string(max_value));
    }
}

void validateDrawCoordinate(int value, const std::string & parameter_name)
{
    validateNonNegative(value, parameter_name);
    validateMax(value, MAX_11_BIT_VALUE, parameter_name);
}

void validateColor(int value, const std::string & parameter_name)
{
    validateNonNegative(value, parameter_name);
    validateMax(value, MAX_COLOR, parameter_name);
}

} // namespace

LineUI::LineUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("line_ui", options)
{
    this->declare_parameter<std::string>("shape_name", DEFAULT_LINE_UI_SHAPE_NAME);
    this->declare_parameter<int>("start_x", start_x_);
    this->declare_parameter<int>("start_y", start_y_);
    this->declare_parameter<int>("end_x", end_x_);
    this->declare_parameter<int>("end_y", end_y_);
    this->declare_parameter<int>("color", color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<double>("time_out_s", time_out_s_);
    this->declare_parameter<bool>("auto_resolve_conflicts", auto_resolve_conflicts_);

    std::string shape_name_str;
    this->get_parameter("shape_name", shape_name_str);
    this->get_parameter("start_x", start_x_);
    this->get_parameter("start_y", start_y_);
    this->get_parameter("end_x", end_x_);
    this->get_parameter("end_y", end_y_);
    this->get_parameter("color", color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("width", width_);
    this->get_parameter("time_out_s", time_out_s_);
    this->get_parameter("auto_resolve_conflicts", auto_resolve_conflicts_);

    stringToShapeName(shape_name_str, this->get_logger(), shape_name_);
    validateDrawCoordinate(start_x_, "start_x");
    validateDrawCoordinate(start_y_, "start_y");
    validateDrawCoordinate(end_x_, "end_x");
    validateDrawCoordinate(end_y_, "end_y");
    validateColor(color_, "color");
    validateNonNegative(layer_, "layer");
    validateMax(layer_, MAX_LAYER, "layer");
    validateNonNegative(width_, "width");
    validateMax(width_, MAX_10_BIT_VALUE, "width");
    validateFinite(time_out_s_, "time_out_s");
    validateNonNegative(time_out_s_, "time_out_s");
    if (time_out_s_ <= 0.0) {
        throw std::runtime_error("time_out_s should be greater than 0");
    }

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(time_out_s_, 0.01)));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "Shape name: %s", shape_name_str.c_str());
    RCLCPP_INFO(this->get_logger(), "Line start: (%d, %d)", start_x_, start_y_);
    RCLCPP_INFO(this->get_logger(), "Line end: (%d, %d)", end_x_, end_y_);
    RCLCPP_INFO(this->get_logger(), "Color: %d", color_);
    RCLCPP_INFO(this->get_logger(), "Layer: %d", layer_);
    RCLCPP_INFO(this->get_logger(), "Width: %d", width_);
    RCLCPP_INFO(this->get_logger(), "Time out: %f", time_out_s_);
    RCLCPP_INFO(
        this->get_logger(),
        "Auto resolve conflicts: %s",
        auto_resolve_conflicts_ ? "true" : "false");
}

void LineUI::render_timer_callback()
{
    if (line_drawn_.load() || draw_in_flight_.exchange(true)) {
        return;
    }

    submit_line();
}

void LineUI::submit_line()
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name_;
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_LINE;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color_);
    request->width = static_cast<uint16_t>(width_);
    request->start_x = static_cast<uint16_t>(start_x_);
    request->start_y = static_cast<uint16_t>(start_y_);
    request->end_x = static_cast<uint16_t>(end_x_);
    request->end_y = static_cast<uint16_t>(end_y_);

    DrawRequestOptions options;
    options.auto_resolve_conflicts = auto_resolve_conflicts_;
    options.on_complete = [this](const DrawShapeResult & result) {
            const bool success = result.success && result.response.success;
            line_drawn_.store(success);
            draw_in_flight_.store(false);
            if (!success) {
                RCLCPP_ERROR_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    1000,
                    "Failed to draw line");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::LineUI)
