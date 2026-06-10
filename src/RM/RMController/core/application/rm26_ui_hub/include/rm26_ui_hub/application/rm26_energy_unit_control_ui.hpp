#ifndef RM26_ENERGY_UNIT_CONTROL_UI_HPP
#define RM26_ENERGY_UNIT_CONTROL_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rm26_ui_hub
{

const std::string DEFAULT_ENERGY_UNIT_INFO_SHAPE_NAME = "EUI";
const std::string DEFAULT_ENERGY_UNIT_HINT_SHAPE_NAME = "EUH";

class EnergyUnitControlUI : public GeneralUiDrawer
{
public:
    explicit EnergyUnitControlUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    using Trigger = std_srvs::srv::Trigger;
    using TriggerResult = ServiceCallResult<Trigger>;

    enum class Operation
    {
        Op1,
        Op2,
    };

    struct InsideTarget
    {
        std::string name;
        std::string place_service;
        std::string get_service;
    };

    struct ButtonInput
    {
        std::string topic;
        std::string name;
        bool is_trigger{false};
        bool previous_state{false};
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription;
    };

    ButtonInput target_scroll_button_;
    ButtonInput op1_button_;
    ButtonInput op2_button_;

    std::vector<InsideTarget> inside_targets_;
    std::vector<rclcpp::Client<Trigger>::SharedPtr> inside_place_clients_;
    std::vector<rclcpp::Client<Trigger>::SharedPtr> inside_get_clients_;

    ShapeName info_shape_name_{};
    ShapeName hint_shape_name_{};
    int info_base_x_ = 0;
    int info_base_y_ = 0;
    int hint_base_x_ = 0;
    int hint_base_y_ = 30;
    int character_baise_x_ = 0;
    int character_baise_y_ = 0;
    int info_color_ = 1;
    int hint_color_ = 1;
    int busy_color_ = 3;
    int layer_ = 0;
    int width_ = 4;
    int font_size_ = 20;
    int max_text_length_ = 30;
    double render_frequency_hz_ = 5.0;
    int subscription_queue_size_ = 10;
    double wait_for_service_timeout_s_ = 0.0;
    double service_response_timeout_s_ = 5.0;

    std::string mode_label_ = "Inside";
    std::string op1_name_ = "Place";
    std::string op2_name_ = "Get";
    std::string no_target_text_ = "None";

    std::size_t inside_target_index_{0};

    bool inside_service_request_in_flight_{false};
    uint64_t pending_service_sequence_{0};
    std::optional<int64_t> pending_service_request_id_;
    rclcpp::Client<Trigger>::SharedPtr pending_service_client_;
    std::string pending_service_name_;
    rclcpp::TimerBase::SharedPtr service_response_timeout_timer_;

    rclcpp::TimerBase::SharedPtr render_timer_;

    void load_parameters();
    void validate_parameters() const;
    void create_button_subscriptions();
    void create_output_interfaces();

    void handle_button_message(
        ButtonInput & button,
        const std_msgs::msg::Bool::SharedPtr msg,
        const std::function<void()> & action);
    void scroll_target();
    void handle_operation(Operation operation);
    void call_inside_operation(Operation operation);
    bool wait_for_inside_service(
        const rclcpp::Client<Trigger>::SharedPtr & client,
        const std::string & service_name);
    void handle_inside_service_result(
        uint64_t request_sequence,
        const std::string & service_name,
        const TriggerResult & result);
    void handle_inside_service_timeout(uint64_t request_sequence);
    void clear_pending_inside_service();

    void render_timer_callback();
    void submit_text(
        const ShapeName & shape_name,
        const std::string & text,
        int color,
        int base_x,
        int base_y);
    std::string build_info_text() const;
    std::string build_hint_text() const;
    std::string current_mode_label() const;
    std::string current_target_name() const;
    std::string current_op1_name() const;
    std::string current_op2_name() const;
    std::string sanitize_text(const std::string & text) const;
};

} // namespace rm26_ui_hub

#endif // RM26_ENERGY_UNIT_CONTROL_UI_HPP
