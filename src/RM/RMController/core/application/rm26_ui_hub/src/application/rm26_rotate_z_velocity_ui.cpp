#include "rm26_ui_hub/application/rm26_rotate_z_velocity_ui.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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

void validateFinite(double value, const std::string & parameter_name)
{
    if (!std::isfinite(value)) {
        throw std::runtime_error(parameter_name + " should be finite");
    }
}

void validatePositive(double value, const std::string & parameter_name)
{
    if (value <= 0.0) {
        throw std::runtime_error(parameter_name + " should be greater than 0");
    }
}

void validateNonNegative(int value, const std::string & parameter_name)
{
    if (value < 0) {
        throw std::runtime_error(parameter_name + " should be non-negative");
    }
}

void validatePositive(int value, const std::string & parameter_name)
{
    if (value <= 0) {
        throw std::runtime_error(parameter_name + " should be greater than 0");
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

void validateNonEmpty(const std::string & value, const std::string & parameter_name)
{
    if (value.empty()) {
        throw std::runtime_error(parameter_name + " should not be empty");
    }
}

} // namespace

RotateZVelocityUI::RotateZVelocityUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("rotate_z_velocity_ui", options)
{
    load_parameters();
    validate_parameters();
    create_interfaces();

    RCLCPP_INFO(this->get_logger(), "Input topic: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Velocity topic/control source: %s", velocity_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Activation mode: %s", activation_mode_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "Angular Z velocity: %.3f", z_velocity_);
    RCLCPP_INFO(this->get_logger(), "Publish rate: %.3f Hz", publish_rate_hz_);
    RCLCPP_INFO(
        this->get_logger(),
        "Set current control source service: %s",
        set_current_source_service_name_.c_str());
}

void RotateZVelocityUI::load_parameters()
{
    this->declare_parameter<std::string>("input_topic", input_topic_);
    this->declare_parameter<std::string>("velocity_topic", velocity_topic_);
    this->declare_parameter<std::string>("activation_mode", activation_mode_name_);
    this->declare_parameter<double>("z_velocity", z_velocity_);
    this->declare_parameter<double>("publish_rate_hz", publish_rate_hz_);
    this->declare_parameter<std::string>("frame_id", frame_id_);
    this->declare_parameter<int>("subscription_queue_size", subscription_queue_size_);
    this->declare_parameter<std::string>(
        "get_current_chassis_control_source_service_name",
        get_current_source_service_name_);
    this->declare_parameter<std::string>(
        "set_current_chassis_control_source_service_name",
        set_current_source_service_name_);
    this->declare_parameter<double>("service_response_timeout_s", service_response_timeout_s_);
    this->declare_parameter<double>("service_retry_period_s", service_retry_period_s_);
    this->declare_parameter<bool>("publish_zero_on_stop", publish_zero_on_stop_);
    this->declare_parameter<bool>(
        "restore_previous_source_on_stop",
        restore_previous_source_on_stop_);

    this->declare_parameter<std::string>(
        "shape_name",
        DEFAULT_ROTATE_Z_VELOCITY_SHAPE_NAME);
    this->declare_parameter<int>("base_x", base_x_);
    this->declare_parameter<int>("base_y", base_y_);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<int>("color", color_);
    this->declare_parameter<int>("active_color", active_color_);
    this->declare_parameter<int>("switching_color", switching_color_);
    this->declare_parameter<int>("error_color", error_color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<int>("max_text_length", max_text_length_);
    this->declare_parameter<double>("render_frequency_hz", render_frequency_hz_);
    this->declare_parameter<std::string>("status_prefix", status_prefix_);

    std::string shape_name_str;
    this->get_parameter("input_topic", input_topic_);
    this->get_parameter("velocity_topic", velocity_topic_);
    this->get_parameter("activation_mode", activation_mode_name_);
    this->get_parameter("z_velocity", z_velocity_);
    this->get_parameter("publish_rate_hz", publish_rate_hz_);
    this->get_parameter("frame_id", frame_id_);
    this->get_parameter("subscription_queue_size", subscription_queue_size_);
    this->get_parameter(
        "get_current_chassis_control_source_service_name",
        get_current_source_service_name_);
    this->get_parameter(
        "set_current_chassis_control_source_service_name",
        set_current_source_service_name_);
    this->get_parameter("service_response_timeout_s", service_response_timeout_s_);
    this->get_parameter("service_retry_period_s", service_retry_period_s_);
    this->get_parameter("publish_zero_on_stop", publish_zero_on_stop_);
    this->get_parameter("restore_previous_source_on_stop", restore_previous_source_on_stop_);
    this->get_parameter("shape_name", shape_name_str);
    this->get_parameter("base_x", base_x_);
    this->get_parameter("base_y", base_y_);
    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("color", color_);
    this->get_parameter("active_color", active_color_);
    this->get_parameter("switching_color", switching_color_);
    this->get_parameter("error_color", error_color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("max_text_length", max_text_length_);
    this->get_parameter("render_frequency_hz", render_frequency_hz_);
    this->get_parameter("status_prefix", status_prefix_);

    stringToShapeName(shape_name_str, this->get_logger(), shape_name_);
    activation_mode_ = parse_activation_mode(activation_mode_name_);
}

void RotateZVelocityUI::validate_parameters() const
{
    validateNonEmpty(input_topic_, "input_topic");
    validateNonEmpty(velocity_topic_, "velocity_topic");
    validateNonEmpty(frame_id_, "frame_id");
    validateNonEmpty(
        get_current_source_service_name_,
        "get_current_chassis_control_source_service_name");
    validateNonEmpty(
        set_current_source_service_name_,
        "set_current_chassis_control_source_service_name");
    validateFinite(z_velocity_, "z_velocity");
    validateFinite(publish_rate_hz_, "publish_rate_hz");
    validateFinite(service_response_timeout_s_, "service_response_timeout_s");
    validateFinite(service_retry_period_s_, "service_retry_period_s");
    validateFinite(render_frequency_hz_, "render_frequency_hz");
    validatePositive(publish_rate_hz_, "publish_rate_hz");
    validatePositive(service_response_timeout_s_, "service_response_timeout_s");
    validatePositive(service_retry_period_s_, "service_retry_period_s");
    validatePositive(render_frequency_hz_, "render_frequency_hz");
    validatePositive(subscription_queue_size_, "subscription_queue_size");
    validateDrawCoordinate(base_x_ + character_baise_x_, "base_x + character_baise_x");
    validateDrawCoordinate(base_y_ + character_baise_y_, "base_y + character_baise_y");
    validateColor(color_, "color");
    validateColor(active_color_, "active_color");
    validateColor(switching_color_, "switching_color");
    validateColor(error_color_, "error_color");
    validateNonNegative(layer_, "layer");
    validateMax(layer_, MAX_LAYER, "layer");
    validateNonNegative(width_, "width");
    validateMax(width_, MAX_10_BIT_VALUE, "width");
    validateNonNegative(font_size_, "font_size");
    validateMax(font_size_, MAX_9_BIT_VALUE, "font_size");
    validateNonNegative(max_text_length_, "max_text_length");
    if (max_text_length_ > MAX_DRAW_SHAPE_TEXT_LENGTH) {
        throw std::runtime_error("max_text_length should be no greater than 30");
    }
}

void RotateZVelocityUI::create_interfaces()
{
    velocity_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
        velocity_topic_,
        rclcpp::QoS(10));
    get_current_source_client_ =
        this->create_client<GetCurrentChassisControlSource>(get_current_source_service_name_);
    set_current_source_client_ =
        this->create_client<SetCurrentChassisControlSource>(set_current_source_service_name_);
    input_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
        input_topic_,
        rclcpp::QoS(static_cast<std::size_t>(subscription_queue_size_)),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            handle_input_message(msg);
        });

    const auto publish_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_hz_));
    publish_timer_ = this->create_wall_timer(
        publish_period,
        [this]() {
            publish_timer_callback();
        });

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / render_frequency_hz_));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });
}

RotateZVelocityUI::ActivationMode RotateZVelocityUI::parse_activation_mode(
    const std::string & mode)
{
    if (mode == "true_hold") {
        return ActivationMode::TrueHold;
    }
    if (mode == "rising_toggle") {
        return ActivationMode::RisingToggle;
    }
    throw std::runtime_error(
              "activation_mode should be one of: true_hold, rising_toggle");
}

void RotateZVelocityUI::handle_input_message(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (activation_mode_ == ActivationMode::TrueHold) {
        set_desired_active(msg->data);
        previous_input_state_ = msg->data;
        return;
    }

    const bool is_rising_edge = msg->data && !previous_input_state_;
    previous_input_state_ = msg->data;
    if (is_rising_edge) {
        set_desired_active(!desired_active_);
    }
}

void RotateZVelocityUI::set_desired_active(bool active)
{
    if (desired_active_ == active) {
        return;
    }

    desired_active_ = active;
    if (desired_active_) {
        begin_activation();
        return;
    }

    request_stop();
}

void RotateZVelocityUI::begin_activation()
{
    cancel_activation_retry();
    cancel_pending_service_requests();
    active_ = false;
    target_switch_requested_ = false;
    original_source_.reset();
    last_error_.clear();
    state_ = State::Switching;
    call_get_original_source();
}

void RotateZVelocityUI::request_stop()
{
    cancel_activation_retry();

    const bool was_active = active_;
    active_ = false;
    if ((was_active || state_ == State::Switching) && publish_zero_on_stop_) {
        publish_zero_twist();
    }

    if (pending_operation_ == PendingOperation::SetTargetSource && original_source_.has_value()) {
        state_ = State::Restoring;
        return;
    }
    if (pending_operation_ == PendingOperation::RestoreOriginalSource) {
        state_ = State::Restoring;
        return;
    }

    cancel_pending_service_requests();
    if (should_restore_original_source()) {
        call_restore_original_source();
        return;
    }

    mark_off();
}

void RotateZVelocityUI::mark_off()
{
    active_ = false;
    target_switch_requested_ = false;
    original_source_.reset();
    last_error_.clear();
    state_ = State::Off;
}

void RotateZVelocityUI::call_get_original_source()
{
    if (!get_current_source_client_->service_is_ready()) {
        fail_activation(
            "Current control source service is not ready",
            true);
        return;
    }

    auto request = std::make_shared<GetCurrentChassisControlSource::Request>();
    const uint64_t request_sequence = ++service_sequence_;
    pending_operation_ = PendingOperation::GetOriginalSource;
    get_current_source_request_id_ = asyncSendRequest<GetCurrentChassisControlSource>(
        get_current_source_client_,
        request,
        [this, request_sequence](const GetCurrentChassisControlSourceResult & result) {
            handle_get_original_source_result(request_sequence, result);
        });
    start_service_timeout(request_sequence);
}

void RotateZVelocityUI::call_set_target_source()
{
    if (!set_current_source_client_->service_is_ready()) {
        fail_activation(
            "Set current control source service is not ready",
            true);
        return;
    }

    auto request = std::make_shared<SetCurrentChassisControlSource::Request>();
    request->source = velocity_topic_;
    const uint64_t request_sequence = ++service_sequence_;
    target_switch_requested_ = true;
    pending_operation_ = PendingOperation::SetTargetSource;
    set_current_source_request_id_ = asyncSendRequest<SetCurrentChassisControlSource>(
        set_current_source_client_,
        request,
        [this, request_sequence](const SetCurrentChassisControlSourceResult & result) {
            handle_set_target_source_result(request_sequence, result);
        });
    start_service_timeout(request_sequence);
}

void RotateZVelocityUI::call_restore_original_source()
{
    if (!should_restore_original_source()) {
        mark_off();
        return;
    }

    if (!set_current_source_client_->service_is_ready()) {
        fail_restore("Set current control source service is not ready while restoring");
        return;
    }

    auto request = std::make_shared<SetCurrentChassisControlSource::Request>();
    request->source = *original_source_;
    const uint64_t request_sequence = ++service_sequence_;
    pending_operation_ = PendingOperation::RestoreOriginalSource;
    state_ = State::Restoring;
    set_current_source_request_id_ = asyncSendRequest<SetCurrentChassisControlSource>(
        set_current_source_client_,
        request,
        [this, request_sequence](const SetCurrentChassisControlSourceResult & result) {
            handle_restore_original_source_result(request_sequence, result);
        });
    start_service_timeout(request_sequence);
}

void RotateZVelocityUI::handle_get_original_source_result(
    uint64_t request_sequence,
    const GetCurrentChassisControlSourceResult & result)
{
    if (request_sequence != service_sequence_ ||
        pending_operation_ != PendingOperation::GetOriginalSource)
    {
        return;
    }

    clear_pending_service(PendingOperation::GetOriginalSource);

    if (!desired_active_) {
        mark_off();
        return;
    }

    if (!result.success) {
        fail_activation(
            "Failed to call current control source service: " + result.message,
            true);
        return;
    }

    original_source_ = result.response.source;
    if (result.response.source == velocity_topic_) {
        active_ = true;
        state_ = State::Active;
        return;
    }

    call_set_target_source();
}

void RotateZVelocityUI::handle_set_target_source_result(
    uint64_t request_sequence,
    const SetCurrentChassisControlSourceResult & result)
{
    if (request_sequence != service_sequence_ ||
        pending_operation_ != PendingOperation::SetTargetSource)
    {
        return;
    }

    clear_pending_service(PendingOperation::SetTargetSource);

    if (!desired_active_) {
        if (should_restore_original_source()) {
            call_restore_original_source();
        } else {
            mark_off();
        }
        return;
    }

    if (!result.success) {
        fail_activation(
            "Failed to call set control source service: " + result.message,
            true);
        return;
    }
    if (!result.response.success) {
        fail_activation(
            "Set control source service failed: " + result.response.message,
            true);
        return;
    }
    if (result.response.current_source != velocity_topic_) {
        fail_activation(
            "Set control source service returned current source '" +
            result.response.current_source + "'",
            true);
        return;
    }

    active_ = true;
    last_error_.clear();
    state_ = State::Active;
}

void RotateZVelocityUI::handle_restore_original_source_result(
    uint64_t request_sequence,
    const SetCurrentChassisControlSourceResult & result)
{
    if (request_sequence != service_sequence_ ||
        pending_operation_ != PendingOperation::RestoreOriginalSource)
    {
        return;
    }

    const std::optional<std::string> expected_source = original_source_;
    clear_pending_service(PendingOperation::RestoreOriginalSource);

    if (!result.success) {
        fail_restore(
            "Failed to call set control source service while restoring: " + result.message);
        return;
    }
    if (!result.response.success) {
        fail_restore(
            "Restore control source service failed: " + result.response.message);
        return;
    }
    if (expected_source.has_value() && result.response.current_source != *expected_source) {
        fail_restore(
            "Restore control source service returned current source '" +
            result.response.current_source + "'");
        return;
    }

    mark_off();
}

void RotateZVelocityUI::start_service_timeout(uint64_t request_sequence)
{
    cancel_service_timeout();
    const auto timeout_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(service_response_timeout_s_));
    service_timeout_timer_ = this->create_wall_timer(
        timeout_period,
        [this, request_sequence]() {
            handle_service_timeout(request_sequence);
        });
}

void RotateZVelocityUI::handle_service_timeout(uint64_t request_sequence)
{
    if (request_sequence != service_sequence_ ||
        pending_operation_ == PendingOperation::None)
    {
        return;
    }

    const PendingOperation timed_out_operation = pending_operation_;
    cancel_pending_service_requests();

    if (timed_out_operation == PendingOperation::RestoreOriginalSource) {
        fail_restore("Timed out waiting for control source restore response");
        return;
    }

    if (!desired_active_) {
        if (should_restore_original_source()) {
            call_restore_original_source();
        } else {
            mark_off();
        }
        return;
    }

    fail_activation("Timed out waiting for control source service response", true);
}

void RotateZVelocityUI::clear_pending_service(PendingOperation expected_operation)
{
    if (pending_operation_ != expected_operation) {
        return;
    }

    get_current_source_request_id_.reset();
    set_current_source_request_id_.reset();
    pending_operation_ = PendingOperation::None;
    cancel_service_timeout();
}

void RotateZVelocityUI::cancel_pending_service_requests()
{
    if (get_current_source_request_id_.has_value()) {
        get_current_source_client_->remove_pending_request(*get_current_source_request_id_);
        get_current_source_request_id_.reset();
    }
    if (set_current_source_request_id_.has_value()) {
        set_current_source_client_->remove_pending_request(*set_current_source_request_id_);
        set_current_source_request_id_.reset();
    }
    if (pending_operation_ != PendingOperation::None) {
        ++service_sequence_;
    }
    pending_operation_ = PendingOperation::None;
    cancel_service_timeout();
}

void RotateZVelocityUI::cancel_service_timeout()
{
    if (service_timeout_timer_) {
        service_timeout_timer_->cancel();
        service_timeout_timer_.reset();
    }
}

void RotateZVelocityUI::schedule_activation_retry()
{
    if (!desired_active_) {
        return;
    }

    cancel_activation_retry();
    if (service_retry_period_s_ == 0.0) {
        begin_activation();
        return;
    }

    const auto retry_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(service_retry_period_s_));
    service_retry_timer_ = this->create_wall_timer(
        retry_period,
        [this]() {
            if (service_retry_timer_) {
                service_retry_timer_->cancel();
            }
            if (desired_active_) {
                begin_activation();
            }
        });
}

void RotateZVelocityUI::cancel_activation_retry()
{
    if (service_retry_timer_) {
        service_retry_timer_->cancel();
        service_retry_timer_.reset();
    }
}

void RotateZVelocityUI::fail_activation(const std::string & message, bool allow_retry)
{
    active_ = false;
    state_ = State::Error;
    last_error_ = message;
    RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "Rotate Z velocity activation failed: %s",
        message.c_str());
    if (allow_retry) {
        schedule_activation_retry();
    }
}

void RotateZVelocityUI::fail_restore(const std::string & message)
{
    active_ = false;
    state_ = State::Error;
    last_error_ = message;
    target_switch_requested_ = false;
    original_source_.reset();
    RCLCPP_ERROR(
        this->get_logger(),
        "Rotate Z velocity restore failed: %s",
        message.c_str());
}

bool RotateZVelocityUI::should_restore_original_source() const
{
    return restore_previous_source_on_stop_ &&
           original_source_.has_value() &&
           *original_source_ != velocity_topic_ &&
           target_switch_requested_;
}

void RotateZVelocityUI::publish_timer_callback()
{
    if (!desired_active_ || !active_ || state_ != State::Active) {
        return;
    }

    publish_twist(z_velocity_);
}

void RotateZVelocityUI::render_timer_callback()
{
    submit_status_text();
}

void RotateZVelocityUI::publish_twist(double angular_z)
{
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = frame_id_;
    msg.twist.angular.z = angular_z;
    velocity_publisher_->publish(msg);
}

void RotateZVelocityUI::publish_zero_twist()
{
    publish_twist(0.0);
}

void RotateZVelocityUI::submit_status_text()
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name_;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(current_status_color());
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = sanitize_text(build_status_text());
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
                    "Failed to update rotate Z velocity status text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

std::string RotateZVelocityUI::build_status_text() const
{
    switch (state_) {
    case State::Off:
        return status_prefix_ + "OFF";
    case State::Switching:
        return status_prefix_ + "SWITCH";
    case State::Active:
        return status_prefix_ + "ACTIVE";
    case State::Restoring:
        return status_prefix_ + "RESTORE";
    case State::Error:
        return status_prefix_ + "ERROR";
    }

    return status_prefix_ + "UNKNOWN";
}

int RotateZVelocityUI::current_status_color() const
{
    switch (state_) {
    case State::Active:
        return active_color_;
    case State::Switching:
    case State::Restoring:
        return switching_color_;
    case State::Error:
        return error_color_;
    case State::Off:
        return color_;
    }

    return color_;
}

std::string RotateZVelocityUI::sanitize_text(const std::string & text) const
{
    return sanitizeTextForDrawShape(text, static_cast<size_t>(max_text_length_));
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::RotateZVelocityUI)
