#include "rm26_ui_hub/application/rm26_energy_unit_control_ui.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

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
    const std::string & parameter_name,
    ShapeName & shape_name)
{
    if (shape_name_str.size() != 3) {
        throw std::runtime_error(parameter_name + " should be 3 characters long");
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

void validateStringVectorSameSize(
    const std::vector<std::string> & names,
    const std::vector<std::string> & values,
    const std::string & values_parameter_name)
{
    if (names.size() != values.size()) {
        throw std::runtime_error(
                  values_parameter_name + " size should match target_names size");
    }
}

void validateNoEmptyString(
    const std::vector<std::string> & values,
    const std::string & parameter_name)
{
    for (const auto & value : values) {
        if (value.empty()) {
            throw std::runtime_error(parameter_name + " should not contain empty strings");
        }
    }
}

} // namespace

EnergyUnitControlUI::EnergyUnitControlUI(rclcpp::NodeOptions options)
    : GeneralUiDrawer("energy_unit_control_ui", options)
{
    load_parameters();
    validate_parameters();
    create_output_interfaces();
    create_button_subscriptions();

    const auto render_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / render_frequency_hz_));
    render_timer_ = this->create_wall_timer(
        render_period,
        [this]() {
            render_timer_callback();
        });

    RCLCPP_INFO(
        this->get_logger(),
        "EnergyUnitControlUI ready: targets=%zu",
        inside_targets_.size());
    RCLCPP_INFO(
        this->get_logger(),
        "Buttons: scroll=%s, op1=%s, op2=%s",
        target_scroll_button_.topic.c_str(),
        op1_button_.topic.c_str(),
        op2_button_.topic.c_str());
}

void EnergyUnitControlUI::load_parameters()
{
    this->declare_parameter<std::string>("target_scroll_button_topic", "~/target_scroll");
    this->declare_parameter<std::string>("op1_button_topic", "~/op1");
    this->declare_parameter<std::string>("op2_button_topic", "~/op2");
    this->declare_parameter<std::string>("target_scroll_button_name", "Target");
    this->declare_parameter<std::string>("op1_button_name", "Key");
    this->declare_parameter<std::string>("op2_button_name", "Key");
    this->declare_parameter<bool>("is_button_target_scroll_trigger", false);
    this->declare_parameter<bool>("is_button_op1_trigger", false);
    this->declare_parameter<bool>("is_button_op2_trigger", false);
    this->declare_parameter<bool>("is_botton_target_scroll_trigger", false);
    this->declare_parameter<bool>("is_botton_op1_trigger", false);
    this->declare_parameter<bool>("is_botton_op2_trigger", false);

    this->declare_parameter<std::vector<std::string> >(
        "target_names",
        std::vector<std::string>{});
    this->declare_parameter<std::vector<std::string> >(
        "place_trigger_service",
        std::vector<std::string>{});
    this->declare_parameter<std::vector<std::string> >(
        "get_trigger_service",
        std::vector<std::string>{});

    this->declare_parameter<std::string>(
        "info_shape_name",
        DEFAULT_ENERGY_UNIT_INFO_SHAPE_NAME);
    this->declare_parameter<std::string>(
        "hint_shape_name",
        DEFAULT_ENERGY_UNIT_HINT_SHAPE_NAME);
    this->declare_parameter<int>("info_base_x", info_base_x_);
    this->declare_parameter<int>("info_base_y", info_base_y_);
    this->declare_parameter<int>("hint_base_x", hint_base_x_);
    this->declare_parameter<int>("hint_base_y", hint_base_y_);
    this->declare_parameter<int>("base_x", 0);
    this->declare_parameter<int>("base_y", 0);
    this->declare_parameter<int>("line_spacing", 30);
    this->declare_parameter<int>("character_baise_x", character_baise_x_);
    this->declare_parameter<int>("character_baise_y", character_baise_y_);
    this->declare_parameter<int>("info_color", info_color_);
    this->declare_parameter<int>("hint_color", hint_color_);
    this->declare_parameter<int>("busy_color", busy_color_);
    this->declare_parameter<int>("layer", layer_);
    this->declare_parameter<int>("width", width_);
    this->declare_parameter<int>("font_size", font_size_);
    this->declare_parameter<int>("max_text_length", max_text_length_);
    this->declare_parameter<double>("render_frequency_hz", render_frequency_hz_);
    this->declare_parameter<int>("subscription_queue_size", subscription_queue_size_);
    this->declare_parameter<double>("wait_for_service_timeout_s", wait_for_service_timeout_s_);
    this->declare_parameter<double>("service_response_timeout_s", service_response_timeout_s_);

    this->declare_parameter<std::string>("mode_label", mode_label_);
    this->declare_parameter<std::string>("op1_name", op1_name_);
    this->declare_parameter<std::string>("op2_name", op2_name_);
    this->declare_parameter<std::string>("no_target_text", no_target_text_);

    this->get_parameter("target_scroll_button_topic", target_scroll_button_.topic);
    this->get_parameter("op1_button_topic", op1_button_.topic);
    this->get_parameter("op2_button_topic", op2_button_.topic);
    this->get_parameter("target_scroll_button_name", target_scroll_button_.name);
    this->get_parameter("op1_button_name", op1_button_.name);
    this->get_parameter("op2_button_name", op2_button_.name);
    this->get_parameter("is_button_target_scroll_trigger", target_scroll_button_.is_trigger);
    this->get_parameter("is_button_op1_trigger", op1_button_.is_trigger);
    this->get_parameter("is_button_op2_trigger", op2_button_.is_trigger);

    bool legacy_trigger_value = false;
    this->get_parameter("is_botton_target_scroll_trigger", legacy_trigger_value);
    target_scroll_button_.is_trigger = target_scroll_button_.is_trigger || legacy_trigger_value;
    this->get_parameter("is_botton_op1_trigger", legacy_trigger_value);
    op1_button_.is_trigger = op1_button_.is_trigger || legacy_trigger_value;
    this->get_parameter("is_botton_op2_trigger", legacy_trigger_value);
    op2_button_.is_trigger = op2_button_.is_trigger || legacy_trigger_value;

    std::vector<std::string> inside_target_names;
    std::vector<std::string> place_services;
    std::vector<std::string> get_services;
    this->get_parameter("target_names", inside_target_names);
    this->get_parameter("place_trigger_service", place_services);
    this->get_parameter("get_trigger_service", get_services);

    validateStringVectorSameSize(
        inside_target_names,
        place_services,
        "place_trigger_service");
    validateStringVectorSameSize(
        inside_target_names,
        get_services,
        "get_trigger_service");
    for (std::size_t i = 0; i < inside_target_names.size(); ++i) {
        inside_targets_.push_back({
                inside_target_names[i],
                place_services[i],
                get_services[i],
            });
    }

    std::string info_shape_name_str;
    std::string hint_shape_name_str;
    this->get_parameter("info_shape_name", info_shape_name_str);
    this->get_parameter("hint_shape_name", hint_shape_name_str);
    stringToShapeName(info_shape_name_str, "info_shape_name", info_shape_name_);
    stringToShapeName(hint_shape_name_str, "hint_shape_name", hint_shape_name_);

    int base_x = 0;
    int base_y = 0;
    int line_spacing = 30;
    this->get_parameter("base_x", base_x);
    this->get_parameter("base_y", base_y);
    this->get_parameter("line_spacing", line_spacing);
    this->get_parameter("info_base_x", info_base_x_);
    this->get_parameter("info_base_y", info_base_y_);
    this->get_parameter("hint_base_x", hint_base_x_);
    this->get_parameter("hint_base_y", hint_base_y_);
    if (info_base_x_ == 0 && info_base_y_ == 0 && base_x != 0) {
        info_base_x_ = base_x;
    }
    if (info_base_y_ == 0 && base_y != 0) {
        info_base_y_ = base_y;
    }
    if (hint_base_x_ == 0 && hint_base_y_ == 30 && base_x != 0) {
        hint_base_x_ = base_x;
    }
    if (hint_base_y_ == 30 && base_y != 0) {
        hint_base_y_ = base_y + line_spacing;
    }

    this->get_parameter("character_baise_x", character_baise_x_);
    this->get_parameter("character_baise_y", character_baise_y_);
    this->get_parameter("info_color", info_color_);
    this->get_parameter("hint_color", hint_color_);
    this->get_parameter("busy_color", busy_color_);
    this->get_parameter("layer", layer_);
    this->get_parameter("width", width_);
    this->get_parameter("font_size", font_size_);
    this->get_parameter("max_text_length", max_text_length_);
    this->get_parameter("render_frequency_hz", render_frequency_hz_);
    this->get_parameter("subscription_queue_size", subscription_queue_size_);
    this->get_parameter("wait_for_service_timeout_s", wait_for_service_timeout_s_);
    this->get_parameter("service_response_timeout_s", service_response_timeout_s_);
    this->get_parameter("mode_label", mode_label_);
    this->get_parameter("op1_name", op1_name_);
    this->get_parameter("op2_name", op2_name_);
    this->get_parameter("no_target_text", no_target_text_);
}

void EnergyUnitControlUI::validate_parameters() const
{
    if (target_scroll_button_.topic.empty()) {
        throw std::runtime_error("target_scroll_button_topic should not be empty");
    }
    if (op1_button_.topic.empty()) {
        throw std::runtime_error("op1_button_topic should not be empty");
    }
    if (op2_button_.topic.empty()) {
        throw std::runtime_error("op2_button_topic should not be empty");
    }

    validateNoEmptyString(
        std::vector<std::string>{
            target_scroll_button_.name,
            op1_button_.name,
            op2_button_.name,
            mode_label_,
            op1_name_,
            op2_name_,
            no_target_text_,
        },
        "UI label parameters");

    for (const auto & target : inside_targets_) {
        validateNoEmptyString(
            std::vector<std::string>{
                target.name,
                target.place_service,
                target.get_service,
            },
            "inside target parameters");
    }

    validateFinite(render_frequency_hz_, "render_frequency_hz");
    validateFinite(wait_for_service_timeout_s_, "wait_for_service_timeout_s");
    validateFinite(service_response_timeout_s_, "service_response_timeout_s");
    validatePositive(render_frequency_hz_, "render_frequency_hz");
    validateNonNegative(wait_for_service_timeout_s_, "wait_for_service_timeout_s");
    validateNonNegative(service_response_timeout_s_, "service_response_timeout_s");
    validatePositive(subscription_queue_size_, "subscription_queue_size");
    validateNonNegative(width_, "width");
    validateNonNegative(font_size_, "font_size");
    validateNonNegative(layer_, "layer");
    validateNonNegative(max_text_length_, "max_text_length");
    validateMax(width_, MAX_10_BIT_VALUE, "width");
    validateMax(font_size_, MAX_9_BIT_VALUE, "font_size");
    validateMax(layer_, MAX_LAYER, "layer");
    validateMax(max_text_length_, MAX_DRAW_SHAPE_TEXT_LENGTH, "max_text_length");
    validateColor(info_color_, "info_color");
    validateColor(hint_color_, "hint_color");
    validateColor(busy_color_, "busy_color");
    validateDrawCoordinate(info_base_x_ + character_baise_x_, "info text x");
    validateDrawCoordinate(info_base_y_ + character_baise_y_, "info text y");
    validateDrawCoordinate(hint_base_x_ + character_baise_x_, "hint text x");
    validateDrawCoordinate(hint_base_y_ + character_baise_y_, "hint text y");
}

void EnergyUnitControlUI::create_output_interfaces()
{
    inside_place_clients_.reserve(inside_targets_.size());
    inside_get_clients_.reserve(inside_targets_.size());
    for (const auto & target : inside_targets_) {
        inside_place_clients_.push_back(this->create_client<Trigger>(target.place_service));
        inside_get_clients_.push_back(this->create_client<Trigger>(target.get_service));
    }
}

void EnergyUnitControlUI::create_button_subscriptions()
{
    auto create_subscription =
        [this](
        ButtonInput & button,
        const std::function<void()> & action)
        {
            auto * button_ptr = &button;
            button.subscription = this->create_subscription<std_msgs::msg::Bool>(
                button.topic,
                rclcpp::QoS(static_cast<std::size_t>(subscription_queue_size_)),
                [this, button_ptr, action](const std_msgs::msg::Bool::SharedPtr msg) {
                handle_button_message(*button_ptr, msg, action);
            });
        };

    create_subscription(target_scroll_button_, [this]() {
            scroll_target();
        });
    create_subscription(op1_button_, [this]() {
            handle_operation(Operation::Op1);
        });
    create_subscription(op2_button_, [this]() {
            handle_operation(Operation::Op2);
        });
}

void EnergyUnitControlUI::handle_button_message(
    ButtonInput & button,
    const std_msgs::msg::Bool::SharedPtr msg,
    const std::function<void()> & action)
{
    if (button.is_trigger) {
        if (msg->data) {
            action();
        }
        button.previous_state = msg->data;
        return;
    }

    const bool is_rising_edge = msg->data && !button.previous_state;
    button.previous_state = msg->data;
    if (is_rising_edge) {
        action();
    }
}

void EnergyUnitControlUI::scroll_target()
{
    if (inside_targets_.empty()) {
        RCLCPP_WARN(this->get_logger(), "Ignoring target scroll because no targets exist");
        return;
    }
    inside_target_index_ = (inside_target_index_ + 1) % inside_targets_.size();

    RCLCPP_INFO(
        this->get_logger(),
        "Energy unit UI target switched to %s",
        current_target_name().c_str());
}

void EnergyUnitControlUI::handle_operation(Operation operation)
{
    call_inside_operation(operation);
}

void EnergyUnitControlUI::call_inside_operation(Operation operation)
{
    if (inside_targets_.empty()) {
        RCLCPP_WARN(this->get_logger(), "Ignoring inside operation because no targets exist");
        return;
    }

    if (inside_service_request_in_flight_) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Ignoring inside operation because service '%s' is still in flight",
            pending_service_name_.c_str());
        return;
    }

    const auto target_index = inside_target_index_;
    const auto & target = inside_targets_[target_index];
    const auto client = operation == Operation::Op1 ?
        inside_place_clients_[target_index] :
        inside_get_clients_[target_index];
    const std::string service_name = operation == Operation::Op1 ?
        target.place_service :
        target.get_service;

    if (!wait_for_inside_service(client, service_name)) {
        return;
    }

    auto request = std::make_shared<Trigger::Request>();
    const uint64_t request_sequence = ++pending_service_sequence_;
    inside_service_request_in_flight_ = true;
    pending_service_client_ = client;
    pending_service_name_ = service_name;

    try {
        pending_service_request_id_ = asyncSendRequest<Trigger>(
            client,
            request,
            [this, request_sequence, service_name](const TriggerResult & result) {
                handle_inside_service_result(request_sequence, service_name, result);
            });
    } catch (const std::exception & e) {
        clear_pending_inside_service();
        RCLCPP_ERROR(
            this->get_logger(),
            "Exception while calling inside service '%s': %s",
            service_name.c_str(),
            e.what());
        return;
    }

    if (service_response_timeout_timer_) {
        service_response_timeout_timer_->cancel();
        service_response_timeout_timer_.reset();
    }

    if (service_response_timeout_s_ > 0.0) {
        const auto timeout_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(service_response_timeout_s_));
        service_response_timeout_timer_ = this->create_wall_timer(
            timeout_period,
            [this, request_sequence]() {
                handle_inside_service_timeout(request_sequence);
            });
    }

    RCLCPP_INFO(
        this->get_logger(),
        "Calling inside service '%s' for target %s",
        service_name.c_str(),
        target.name.c_str());
}

bool EnergyUnitControlUI::wait_for_inside_service(
    const rclcpp::Client<Trigger>::SharedPtr & client,
    const std::string & service_name)
{
    if (client->service_is_ready()) {
        return true;
    }

    RCLCPP_ERROR_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "Inside service '%s' is not ready",
        service_name.c_str());
    return false;
}

void EnergyUnitControlUI::handle_inside_service_result(
    uint64_t request_sequence,
    const std::string & service_name,
    const TriggerResult & result)
{
    if (!inside_service_request_in_flight_ ||
        request_sequence != pending_service_sequence_)
    {
        return;
    }

    clear_pending_inside_service();

    if (!result.success) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Failed to call inside service '%s': %s",
            service_name.c_str(),
            result.message.c_str());
        return;
    }

    if (!result.response.success) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Inside service '%s' failed: %s",
            service_name.c_str(),
            result.response.message.c_str());
        return;
    }

    RCLCPP_INFO(
        this->get_logger(),
        "Inside service '%s' succeeded: %s",
        service_name.c_str(),
        result.response.message.c_str());
}

void EnergyUnitControlUI::handle_inside_service_timeout(uint64_t request_sequence)
{
    if (!inside_service_request_in_flight_ ||
        request_sequence != pending_service_sequence_)
    {
        return;
    }

    if (pending_service_client_ && pending_service_request_id_.has_value()) {
        pending_service_client_->remove_pending_request(*pending_service_request_id_);
    }

    const std::string service_name = pending_service_name_;
    clear_pending_inside_service();

    RCLCPP_ERROR(
        this->get_logger(),
        "Timed out waiting %.3f s for inside service '%s'",
        service_response_timeout_s_,
        service_name.c_str());
}

void EnergyUnitControlUI::clear_pending_inside_service()
{
    inside_service_request_in_flight_ = false;
    pending_service_request_id_.reset();
    pending_service_client_.reset();
    pending_service_name_.clear();
    if (service_response_timeout_timer_) {
        service_response_timeout_timer_->cancel();
        service_response_timeout_timer_.reset();
    }
}

void EnergyUnitControlUI::render_timer_callback()
{
    submit_text(
        info_shape_name_,
        build_info_text(),
        inside_service_request_in_flight_ ? busy_color_ : info_color_,
        info_base_x_,
        info_base_y_);
    submit_text(
        hint_shape_name_,
        build_hint_text(),
        hint_color_,
        hint_base_x_,
        hint_base_y_);
}

void EnergyUnitControlUI::submit_text(
    const ShapeName & shape_name,
    const std::string & text,
    int color,
    int base_x,
    int base_y)
{
    auto request = std::make_shared<rm_ui::srv::DrawShape::Request>();
    request->figure_name = shape_name;
    request->layer = static_cast<uint8_t>(layer_);
    request->color = static_cast<uint8_t>(color);
    request->figure_type = rm_ui::srv::DrawShape_Request::TYPE_STRING;
    request->text = sanitize_text(text);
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
                    "Failed to update energy unit control UI text");
            }
        };

    submit_draw_shape_request(request, std::move(options));
}

std::string EnergyUnitControlUI::build_info_text() const
{
    return current_mode_label() + " " + current_target_name() +
           " " + current_op1_name() + "/" + current_op2_name();
}

std::string EnergyUnitControlUI::build_hint_text() const
{
    return "T:" + target_scroll_button_.name +
           " OP1:" + op1_button_.name +
           " OP2:" + op2_button_.name;
}

std::string EnergyUnitControlUI::current_mode_label() const
{
    return mode_label_;
}

std::string EnergyUnitControlUI::current_target_name() const
{
    if (inside_targets_.empty()) {
        return no_target_text_;
    }
    return inside_targets_[inside_target_index_].name;
}

std::string EnergyUnitControlUI::current_op1_name() const
{
    return op1_name_;
}

std::string EnergyUnitControlUI::current_op2_name() const
{
    return op2_name_;
}

std::string EnergyUnitControlUI::sanitize_text(const std::string & text) const
{
    return sanitizeTextForDrawShape(text, static_cast<size_t>(max_text_length_));
}

} // namespace rm26_ui_hub

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm26_ui_hub::EnergyUnitControlUI)
