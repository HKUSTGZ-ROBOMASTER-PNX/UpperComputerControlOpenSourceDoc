#ifndef RM26_CHASSIS_CONTROL_SOURCE_UI_HPP
#define RM26_CHASSIS_CONTROL_SOURCE_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include "rm_message/srv/get_current_chassis_control_source.hpp"

#include <memory>
#include <optional>
#include <string>

namespace rm26_ui_hub
{

const std::string DEFAULT_CHASSIS_CONTROL_SOURCE_SHAPE_NAME = "CCS";

class ChassisControlSourceUI : public GeneralUiDrawer
{
public:
    explicit ChassisControlSourceUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    using GetCurrentChassisControlSource = rm_message::srv::GetCurrentChassisControlSource;
    using GetCurrentChassisControlSourceResult =
        ServiceCallResult<GetCurrentChassisControlSource>;

    std::string service_name_;
    ShapeName shape_name_{};
    int base_x_ = 0;
    int base_y_ = 0;
    int character_baise_x_ = 0;
    int character_baise_y_ = 0;
    int color_ = 1;
    int unavailable_color_ = 3;
    int layer_ = 0;
    int width_ = 4;
    int font_size_ = 20;
    int max_text_length_ = 30;
    double query_period_s_ = 0.5;
    double response_timeout_s_ = 1.0;
    std::string text_prefix_ = "SRC:";
    std::string unavailable_text_ = "SRC:N/A";
    std::string timeout_text_ = "SRC:TIMEOUT";

    rclcpp::Client<GetCurrentChassisControlSource>::SharedPtr client_;
    rclcpp::TimerBase::SharedPtr query_timer_;

    bool request_in_flight_{false};
    int64_t pending_request_id_{0};
    uint64_t pending_sequence_{0};
    std::optional<rclcpp::Time> pending_deadline_;

    void query_timer_callback();
    void handle_service_result(const GetCurrentChassisControlSourceResult & result);
    void submit_source_text(const std::string & text, int color);
    std::string sanitize_text(const std::string & text) const;
};

} // namespace rm26_ui_hub

#endif // RM26_CHASSIS_CONTROL_SOURCE_UI_HPP
