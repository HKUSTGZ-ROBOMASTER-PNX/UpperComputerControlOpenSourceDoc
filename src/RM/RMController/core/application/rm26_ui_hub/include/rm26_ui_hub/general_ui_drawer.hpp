#ifndef RM26_UI_HUB_GENERAL_UI_DRAWER_HPP
#define RM26_UI_HUB_GENERAL_UI_DRAWER_HPP

#include "rm26_ui_hub/ui_hub.hpp"

#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace rm26_ui_hub
{

std::string charArrayToString(const std::array<uint8_t, 3> & char_array);
bool isPrintableAscii(char character);
std::string sanitizeTextForDrawShape(const std::string & text, size_t max_text_length);

using ShapeName = std::array<uint8_t, 3>;

class GeneralUiDrawer : public rclcpp::Node
{
public:
    explicit GeneralUiDrawer(
        std::string node_name,
        rclcpp::NodeOptions options = rclcpp::NodeOptions());

protected:
    using DrawShapeResult = ServiceCallResult<rm_ui::srv::DrawShape>;
    using DeleteShapeResult = ServiceCallResult<rm_ui::srv::DeleteShape>;
    using DeleteLayerResult = ServiceCallResult<rm_ui::srv::DeleteLayer>;

    struct DrawRequestOptions
    {
        bool auto_resolve_conflicts{true};
        std::function<void(const DrawShapeResult & result)> on_complete;
    };

    std::string draw_shape_service_;
    std::string delete_shape_service_;
    std::string delete_layer_service_;
    double wait_for_service_timeout_ = 5.0;
    double call_service_timeout_ = 5.0;

    rclcpp::Client<rm_ui::srv::DrawShape>::SharedPtr draw_shape_client_;
    rclcpp::Client<rm_ui::srv::DeleteShape>::SharedPtr delete_shape_client_;
    rclcpp::Client<rm_ui::srv::DeleteLayer>::SharedPtr delete_layer_client_;

    void submit_draw_shape_request(
        const rm_ui::srv::DrawShape::Request::SharedPtr & request,
        DrawRequestOptions options);

    void submit_delete_shape_request(
        const ShapeName & shape_name,
        const std::optional<rclcpp::Time> & deadline_override = std::nullopt,
        const std::function<void(const DeleteShapeResult & result)> & on_complete = nullptr);

    void submit_delete_layer_request(
        int layer,
        const std::function<void(const DeleteLayerResult & result)> & on_complete = nullptr);

private:
    struct PendingRequestBase
    {
        virtual ~PendingRequestBase() = default;
        virtual bool remove_request(GeneralUiDrawer & drawer) = 0;
        virtual void handle_timeout(GeneralUiDrawer & drawer) = 0;

        std::string description;
        rclcpp::Time deadline{0, 0, RCL_ROS_TIME};
    };

    struct PendingDrawRequest;
    struct PendingDeleteShapeRequest;
    struct PendingDeleteLayerRequest;

    struct DrawRequestState
    {
        rm_ui::srv::DrawShape::Request::SharedPtr desired_request;
        rm_ui::srv::DrawShape::Request::SharedPtr in_flight_request;
        std::optional<DrawRequestOptions> desired_options;
        std::optional<DrawRequestOptions> in_flight_options;
        bool in_flight{false};
    };

    using PendingRequestMap =
        std::unordered_map<int64_t, std::shared_ptr<PendingRequestBase> >;

    std::string build_shape_description(
        const ShapeName & shape_name,
        const std::string & service_name) const;

    rclcpp::Time make_deadline() const;
    bool deadline_expired(const rclcpp::Time & deadline) const;

    template<typename PendingRequestT>
    void register_pending_request(
        int64_t request_id,
        const std::shared_ptr<PendingRequestT> & pending_request);

    std::shared_ptr<PendingRequestBase> take_pending_request(int64_t request_id);

    void cleanup_pending_requests();
    void dispatch_draw_request(const std::string & shape_key);
    void dispatch_next_draw_request();
    void handle_draw_result(
        const std::string & shape_key,
        const rm_ui::srv::DrawShape::Request::SharedPtr & request_snapshot,
        const DrawRequestOptions & options,
        const rclcpp::Time & retry_deadline,
        const DrawShapeResult & result);
    void handle_delete_for_conflict_result(
        const std::string & shape_key,
        const DeleteShapeResult & result);
    void finalize_draw_request(
        const std::string & shape_key,
        const DrawShapeResult & result);

    mutable std::mutex request_mutex_;
    PendingRequestMap pending_requests_;
    std::unordered_map<std::string, DrawRequestState> draw_request_states_;
    bool draw_request_in_flight_{false};
    rclcpp::TimerBase::SharedPtr pending_cleanup_timer_;
};

class Watchdog
{
public:
    explicit Watchdog(double timeout_s)
        : timeout_s_(timeout_s), last_reset_time_(std::chrono::steady_clock::now())
    {
    }

    void reset()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        last_reset_time_ = std::chrono::steady_clock::now();
    }

    bool is_timed_out()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        return std::chrono::duration_cast<std::chrono::duration<double> >(
            now - last_reset_time_)
               .count() > timeout_s_;
    }

private:
    double timeout_s_;
    std::chrono::steady_clock::time_point last_reset_time_;
    std::mutex mutex_;
};

template<typename PendingRequestT>
void GeneralUiDrawer::register_pending_request(
    int64_t request_id,
    const std::shared_ptr<PendingRequestT> & pending_request)
{
    std::lock_guard<std::mutex> lock(request_mutex_);
    pending_requests_[request_id] = pending_request;
}

} // namespace rm26_ui_hub

#endif // RM26_UI_HUB_GENERAL_UI_DRAWER_HPP
