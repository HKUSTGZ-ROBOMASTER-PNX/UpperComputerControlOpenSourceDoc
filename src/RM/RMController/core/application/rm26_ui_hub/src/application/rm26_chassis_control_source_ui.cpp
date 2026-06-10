#include "rm26_ui_hub/application/rm26_chassis_control_source_ui.hpp"

#include <algorithm>
#include <cmath>

namespace rm26_ui_hub
{
namespace
{

constexpr int MAX_DRAW_SHAPE_TEXT_LENGTH = 30;
constexpr int MAX_LAYER = 9;
constexpr int MAX_COLOR = 8;
constexpr int MAX_10_BIT_VALUE = 1023;
constexpr int MAX_11_BIT_VALUE = 2047;
constexpr int MAX_9_BIT_VALUE = 511;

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

void validateNonNegative(double value, const std::string & parameter_name)
{
    if (value < 0.0) {
        throw std::runtime_error(parameter_name + " should be non-negative");
    }
}

void validateFinite(double value, const std::string & parameter_name)
{
    if (!std::isfinite(value)) {
        throw std::runtime_error(parameter_name + " should be finite");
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

void validateColor(int value, const std::string & parameter_name)
{
    validateNonNegative(value, parameter_name);
    validateMax(value, MAX_COLOR, parameter_name);
}

void validateDrawCoordinate(int value, const std::string & parameter_name)
{
    validateNonNegative(value, parameter_name);
    validateMax(value, MAX_11_BIT_VALUE, parameter_name);
}

} // namespace

ChassisControlSourceUI::ChassisControlSourceUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("chassis_control_source_ui", options)
{
    this->declare_parameter<std::string>(
        "service_name",
        "/remote_controller/get_current_chassis_control_source");
    this->declare_parameter<double>("query_period_s", query_period_s_);
    this->declare_parameter<double>("response_timeout_s", response_timeout_s_);
    this->declare_parameter<std::string>("shape_name", DEFAULT_CHASSIS_CONTROL_SOURCE_SHAPE_NAME);
    this->declare_parameter<int>("base_x", base_x_);
    this->declare_parameter<int>("base_y", base_y_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<int>("color", color_);
    this->declare_parameter<int>("unavailable_color", unavailable_color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<std::string>("text_prefix", text_prefix_);
    this->declare_parameter<std::string>("unavailable_text", unavailable_text_);
    this->declare_parameter<std::string>("timeout_text", timeout_text_);
    this->declare_parameter<int>("max_text_length", max_text_length_);

    std::string shape_name_str;
    this->get_parameter("service_name", service_name_);
    this->get_parameter("query_period_s", query_period_s_);
    this->get_parameter("response_timeout_s", response_timeout_s_);
    this->get_parameter("shape_name", shape_name_str);
    this->get_parameter("base_x", base_x_);
    this->get_parameter("base_y", base_y_);
    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("color", color_);
    this->get_parameter("unavailable_color", unavailable_color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("text_prefix", text_prefix_);
    this->get_parameter("unavailable_text", unavailable_text_);
    this->get_parameter("timeout_text", timeout_text_);
    this->get_parameter("max_text_length", max_text_length_);

    stringToShapeName(shape_name_str, this->get_logger(), shape_name_);
    validateFinite(query_period_s_, "query_period_s");
    validateFinite(response_timeout_s_, "response_timeout_s");
    validateNonNegative(query_period_s_, "query_period_s");
    validateNonNegative(response_timeout_s_, "response_timeout_s");
    validateNonNegative(width_, "width");
    validateNonNegative(font_size_, "font_size");
    validateNonNegative(layer_, "layer");
    validateNonNegative(max_text_length_, "max_text_length");
    validateMax(width_, MAX_10_BIT_VALUE, "width");
    validateMax(font_size_, MAX_9_BIT_VALUE, "font_size");
    validateMax(layer_, MAX_LAYER, "layer");
    validateColor(color_, "color");
    validateColor(unavailable_color_, "unavailable_color");
    validateDrawCoordinate(base_x_ + character_baise_x_, "base_x + character_baise_x");
    validateDrawCoordinate(base_y_ + character_baise_y_, "base_y + character_baise_y");
    if (max_text_length_ > MAX_DRAW_SHAPE_TEXT_LENGTH) {
        throw std::runtime_error("max_text_length should be no greater than 30");
    }
    if (query_period_s_ <= 0.0) {
        throw std::runtime_error("query_period_s should be greater than 0");
    }

    client_ = this->create_client<GetCurrentChassisControlSource>(service_name_);
    const auto query_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(query_period_s_, 0.01)));
    query_timer_ = this->create_wall_timer(
        query_period,
        [this]() {
            query_timer_callback();
        });

    RCLCPP_INFO(this->get_logger(), "Chassis control source service: %s", service_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "Query period: %.3f s", query_period_s_);
    RCLCPP_INFO(this->get_logger(), "Response timeout: %.3f s", response_timeout_s_);
    RCLCPP_INFO(this->get_logger(), "Shape name: %s", shape_name_str.c_str());
    RCLCPP_INFO(this->get_logger(), "Base: (%d, %d)", base_x_, base_y_);
}

void ChassisControlSourceUI::query_timer_callback()
{
    if (request_in_flight_) {
        if (pending_deadline_.has_value() && this->get_clock()->now() >= *pending_deadline_) {
            client_->remove_pending_request(pending_request_id_);
            ++pending_sequence_;
            request_in_flight_ = false;
            pending_deadline_.reset();
            submit_source_text(timeout_text_, unavailable_color_);
        }
        return;
    }

    if (!client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Chassis control source service '%s' not ready",
            client_->get_service_name());
        submit_source_text(unavailable_text_, unavailable_color_);
        return;
    }

    auto request = std::make_shared<GetCurrentChassisControlSource::Request>();
    pending_deadline_ =
        this->get_clock()->now() + rclcpp::Duration::from_seconds(response_timeout_s_);
    const uint64_t request_sequence = ++pending_sequence_;
    pending_request_id_ = asyncSendRequest<GetCurrentChassisControlSource>(
        client_,
        request,
        [this, request_sequence](const GetCurrentChassisControlSourceResult & result) {
            if (!request_in_flight_ || request_sequence != pending_sequence_) {
                return;
            }
            request_in_flight_ = false;
            pending_deadline_.reset();
            handle_service_result(result);
        });
    request_in_flight_ = true;
}

void ChassisControlSourceUI::handle_service_result(
    const GetCurrentChassisControlSourceResult & result)
{
    if (!result.success) {
        RCLCPP_ERROR_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Failed to call chassis control source service: %s",
            result.message.c_str());
        submit_source_text(timeout_text_, unavailable_color_);
        return;
    }

    submit_source_text(text_prefix_ + result.response.source, color_);
}

void ChassisControlSourceUI::submit_source_text(const std::string & text, int color)
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name_;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color);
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
                    "Failed to update chassis control source text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

std::string ChassisControlSourceUI::sanitize_text(const std::string & text) const
{
    return sanitizeTextForDrawShape(text, static_cast<size_t>(max_text_length_));
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::ChassisControlSourceUI)
