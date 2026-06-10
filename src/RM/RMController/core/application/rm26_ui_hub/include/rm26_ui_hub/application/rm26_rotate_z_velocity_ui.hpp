#ifndef RM26_ROTATE_Z_VELOCITY_UI_HPP
#define RM26_ROTATE_Z_VELOCITY_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rm_message/srv/get_current_chassis_control_source.hpp"
#include "rm_message/srv/set_current_chassis_control_source.hpp"
#include "std_msgs/msg/bool.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace rm26_ui_hub
{

const std::string DEFAULT_ROTATE_Z_VELOCITY_SHAPE_NAME = "RTZ";

class RotateZVelocityUI : public GeneralUiDrawer
{
public:
    explicit RotateZVelocityUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    using GetCurrentChassisControlSource = rm_message::srv::GetCurrentChassisControlSource;
    using SetCurrentChassisControlSource = rm_message::srv::SetCurrentChassisControlSource;
    using GetCurrentChassisControlSourceResult =
        ServiceCallResult<GetCurrentChassisControlSource>;
    using SetCurrentChassisControlSourceResult =
        ServiceCallResult<SetCurrentChassisControlSource>;

    enum class ActivationMode
    {
        TrueHold,
        RisingToggle,
    };

    enum class State
    {
        Off,
        Switching,
        Active,
        Restoring,
        Error,
    };

    enum class PendingOperation
    {
        None,
        GetOriginalSource,
        SetTargetSource,
        RestoreOriginalSource,
    };

    std::string input_topic_{"~/trigger"};
    std::string velocity_topic_{"/rotate_z_velocity_ui/cmd_vel"};
    std::string activation_mode_name_{"true_hold"};
    ActivationMode activation_mode_{ActivationMode::TrueHold};
    std::string get_current_source_service_name_{
        "/remote_controller/get_current_chassis_control_source"};
    std::string set_current_source_service_name_{
        "/remote_controller/set_current_chassis_control_source"};
    std::string frame_id_{"base_link"};
    double z_velocity_{0.5};
    double publish_rate_hz_{20.0};
    double service_response_timeout_s_{2.0};
    double service_retry_period_s_{0.5};
    int subscription_queue_size_{10};
    bool publish_zero_on_stop_{true};
    bool restore_previous_source_on_stop_{true};

    ShapeName shape_name_{};
    int base_x_{0};
    int base_y_{0};
    int character_baise_x_{0};
    int character_baise_y_{0};
    int color_{1};
    int active_color_{2};
    int switching_color_{6};
    int error_color_{3};
    int layer_{0};
    int width_{4};
    int font_size_{20};
    int max_text_length_{30};
    double render_frequency_hz_{5.0};
    std::string status_prefix_{"Rotate:"};

    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr input_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_publisher_;
    rclcpp::Client<GetCurrentChassisControlSource>::SharedPtr get_current_source_client_;
    rclcpp::Client<SetCurrentChassisControlSource>::SharedPtr set_current_source_client_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    rclcpp::TimerBase::SharedPtr render_timer_;
    rclcpp::TimerBase::SharedPtr service_timeout_timer_;
    rclcpp::TimerBase::SharedPtr service_retry_timer_;

    bool previous_input_state_{false};
    bool desired_active_{false};
    bool active_{false};
    bool target_switch_requested_{false};
    State state_{State::Off};
    PendingOperation pending_operation_{PendingOperation::None};
    std::optional<std::string> original_source_;
    std::optional<int64_t> get_current_source_request_id_;
    std::optional<int64_t> set_current_source_request_id_;
    uint64_t service_sequence_{0};
    std::string last_error_;

    void load_parameters();
    void validate_parameters() const;
    void create_interfaces();

    static ActivationMode parse_activation_mode(const std::string & mode);
    void handle_input_message(const std_msgs::msg::Bool::SharedPtr msg);
    void set_desired_active(bool active);
    void begin_activation();
    void request_stop();
    void mark_off();

    void call_get_original_source();
    void call_set_target_source();
    void call_restore_original_source();
    void handle_get_original_source_result(
        uint64_t request_sequence,
        const GetCurrentChassisControlSourceResult & result);
    void handle_set_target_source_result(
        uint64_t request_sequence,
        const SetCurrentChassisControlSourceResult & result);
    void handle_restore_original_source_result(
        uint64_t request_sequence,
        const SetCurrentChassisControlSourceResult & result);

    void start_service_timeout(uint64_t request_sequence);
    void handle_service_timeout(uint64_t request_sequence);
    void clear_pending_service(PendingOperation expected_operation);
    void cancel_pending_service_requests();
    void cancel_service_timeout();
    void schedule_activation_retry();
    void cancel_activation_retry();
    void fail_activation(const std::string & message, bool allow_retry);
    void fail_restore(const std::string & message);
    bool should_restore_original_source() const;

    void publish_timer_callback();
    void render_timer_callback();
    void publish_twist(double angular_z);
    void publish_zero_twist();
    void submit_status_text();
    std::string build_status_text() const;
    int current_status_color() const;
    std::string sanitize_text(const std::string & text) const;
};

} // namespace rm26_ui_hub

#endif // RM26_ROTATE_Z_VELOCITY_UI_HPP
