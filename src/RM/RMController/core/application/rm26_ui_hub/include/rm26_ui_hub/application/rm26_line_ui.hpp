#ifndef RM26_LINE_UI_HPP
#define RM26_LINE_UI_HPP

#include "rm26_ui_hub/general_ui_drawer.hpp"

#include <atomic>
#include <memory>
#include <string>

namespace rm26_ui_hub
{

const std::string DEFAULT_LINE_UI_SHAPE_NAME = "LIN";

class LineUI : public GeneralUiDrawer
{
public:
    explicit LineUI(rclcpp::NodeOptions options = rclcpp::NodeOptions());

private:
    ShapeName shape_name_{};
    int start_x_ = 0;
    int start_y_ = 0;
    int end_x_ = 100;
    int end_y_ = 100;
    int color_ = 1;
    int layer_ = 0;
    int width_ = 4;
    double time_out_s_ = 0.1;
    bool auto_resolve_conflicts_ = true;

    rclcpp::TimerBase::SharedPtr render_timer_;
    std::atomic_bool line_drawn_{false};
    std::atomic_bool draw_in_flight_{false};

    void render_timer_callback();
    void submit_line();
};

} // namespace rm26_ui_hub

#endif // RM26_LINE_UI_HPP
