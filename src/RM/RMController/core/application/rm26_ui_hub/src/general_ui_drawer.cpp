#include "rm26_ui_hub/general_ui_drawer.hpp"

#include <algorithm>

namespace rm26_ui_hub
{
namespace
{

std::string shapeKey(const ShapeName & shape_name)
{
    return charArrayToString(shape_name);
}

} // namespace

struct GeneralUiDrawer::PendingDrawRequest : public GeneralUiDrawer::PendingRequestBase
{
    PendingDrawRequest(
        std::string shape_key_in,
        ShapeName shape_name_in,
        DrawRequestOptions options_in,
        rclcpp::Time deadline_in,
        rclcpp::Time retry_deadline_in)
        : shape_key(std::move(shape_key_in)),
        shape_name(shape_name_in),
        options(std::move(options_in)),
        retry_deadline(retry_deadline_in)
    {
        deadline = deadline_in;
    }

    bool remove_request(GeneralUiDrawer & drawer) override
    {
        return drawer.draw_shape_client_->remove_pending_request(request_id);
    }

    void handle_timeout(GeneralUiDrawer & drawer) override
    {
        DrawShapeResult result = makeTimeoutResult<rm_ui::srv::DrawShape>(
            "Timed out waiting for response");
        drawer.handle_draw_result(shape_key, nullptr, options, retry_deadline, result);
    }

    int64_t request_id{};
    std::string shape_key;
    ShapeName shape_name;
    DrawRequestOptions options;
    rclcpp::Time retry_deadline{0, 0, RCL_ROS_TIME};
};

struct GeneralUiDrawer::PendingDeleteShapeRequest : public GeneralUiDrawer::PendingRequestBase
{
    PendingDeleteShapeRequest(
        std::string shape_key_in,
        ShapeName shape_name_in,
        std::function<void(const DeleteShapeResult &)> on_complete_in,
        rclcpp::Time deadline_in)
        : shape_key(std::move(shape_key_in)),
        shape_name(shape_name_in),
        on_complete(std::move(on_complete_in))
    {
        deadline = deadline_in;
    }

    bool remove_request(GeneralUiDrawer & drawer) override
    {
        return drawer.delete_shape_client_->remove_pending_request(request_id);
    }

    void handle_timeout(GeneralUiDrawer & drawer) override
    {
        (void)drawer;
        if (on_complete) {
            on_complete(makeTimeoutResult<rm_ui::srv::DeleteShape>(
                    "Timed out waiting for response"));
        }
    }

    int64_t request_id{};
    std::string shape_key;
    ShapeName shape_name;
    std::function<void(const DeleteShapeResult &)> on_complete;
};

struct GeneralUiDrawer::PendingDeleteLayerRequest : public GeneralUiDrawer::PendingRequestBase
{
    PendingDeleteLayerRequest(
        int layer_in,
        std::function<void(const DeleteLayerResult &)> on_complete_in,
        rclcpp::Time deadline_in)
        : layer(layer_in), on_complete(std::move(on_complete_in))
    {
        deadline = deadline_in;
    }

    bool remove_request(GeneralUiDrawer & drawer) override
    {
        return drawer.delete_layer_client_->remove_pending_request(request_id);
    }

    void handle_timeout(GeneralUiDrawer & drawer) override
    {
        (void)drawer;
        if (on_complete) {
            on_complete(makeTimeoutResult<rm_ui::srv::DeleteLayer>(
                    "Timed out waiting for response"));
        }
    }

    int64_t request_id{};
    int layer{};
    std::function<void(const DeleteLayerResult &)> on_complete;
};

std::string charArrayToString(const std::array<uint8_t, 3> & char_array)
{
    return std::string(char_array.data(), char_array.data() + char_array.size());
}

bool isPrintableAscii(char character)
{
    const auto value = static_cast<unsigned char>(character);
    return value >= 32 && value <= 126;
}

std::string sanitizeTextForDrawShape(const std::string & text, size_t max_text_length)
{
    std::string sanitized_text;
    sanitized_text.reserve(std::min(text.size(), max_text_length));

    for (const char character : text) {
        if (sanitized_text.size() >= max_text_length) {
            break;
        }
        if (!isPrintableAscii(character)) {
            continue;
        }
        sanitized_text.push_back(character);
    }

    return sanitized_text;
}

GeneralUiDrawer::GeneralUiDrawer(std::string node_name, rclcpp::NodeOptions options)
    : Node(node_name, options)
{
    this->declare_parameter<std::string>("draw_shape_service", "/rm_ui/draw_shape");
    this->declare_parameter<std::string>("delete_shape_service", "/rm_ui/delete_shape");
    this->declare_parameter<std::string>("delete_layer_service", "/rm_ui/delete_layer");
    this->declare_parameter<double>("wait_for_service_timeout", 5.0);
    this->declare_parameter<double>("call_service_timeout", 5.0);

    this->get_parameter("draw_shape_service", draw_shape_service_);
    this->get_parameter("delete_shape_service", delete_shape_service_);
    this->get_parameter("delete_layer_service", delete_layer_service_);
    this->get_parameter("wait_for_service_timeout", wait_for_service_timeout_);
    this->get_parameter("call_service_timeout", call_service_timeout_);

    RCLCPP_INFO(this->get_logger(), "Draw shape service: %s", draw_shape_service_.c_str());
    RCLCPP_INFO(this->get_logger(), "Delete shape service: %s", delete_shape_service_.c_str());
    RCLCPP_INFO(this->get_logger(), "Delete layer service: %s", delete_layer_service_.c_str());
    RCLCPP_INFO(this->get_logger(), "Wait for service timeout: %.3f s", wait_for_service_timeout_);
    RCLCPP_INFO(this->get_logger(), "Call service timeout: %.3f s", call_service_timeout_);

    draw_shape_client_ = this->create_client<rm_ui::srv::DrawShape>(draw_shape_service_);
    delete_shape_client_ = this->create_client<rm_ui::srv::DeleteShape>(delete_shape_service_);
    delete_layer_client_ = this->create_client<rm_ui::srv::DeleteLayer>(delete_layer_service_);

    pending_cleanup_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() {
            cleanup_pending_requests();
        });
}

void GeneralUiDrawer::submit_draw_shape_request(
    const rm_ui::srv::DrawShape::Request::SharedPtr & request,
    DrawRequestOptions options)
{
    const std::string shape_key = charArrayToString(request->figure_name);
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        auto & state = draw_request_states_[shape_key];
        state.desired_request = std::make_shared<rm_ui::srv::DrawShape::Request>(*request);
        state.desired_options = std::move(options);
    }
    dispatch_draw_request(shape_key);
}

void GeneralUiDrawer::submit_delete_shape_request(
    const ShapeName & shape_name,
    const std::optional<rclcpp::Time> & deadline_override,
    const std::function<void(const DeleteShapeResult & result)> & on_complete)
{
    if (!delete_shape_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Delete shape service '%s' not ready",
            delete_shape_client_->get_service_name());
        if (on_complete) {
            on_complete(makeUnavailableResult<rm_ui::srv::DeleteShape>(
                    "Service not available"));
        }
        return;
    }

    auto request = std::make_shared<rm_ui::srv::DeleteShape::Request>();
    request->figure_name = shape_name;
    const rclcpp::Time deadline =
        deadline_override.has_value() ? *deadline_override : make_deadline();
    auto pending = std::make_shared<PendingDeleteShapeRequest>(
        shapeKey(shape_name),
        shape_name,
        on_complete,
        deadline);
    pending->description = build_shape_description(
        shape_name,
        delete_shape_client_->get_service_name());

    const int64_t request_id = asyncSendRequest<rm_ui::srv::DeleteShape>(
        delete_shape_client_,
        request,
        [this, pending](const DeleteShapeResult & result) {
            auto pending_request = take_pending_request(pending->request_id);
            if (!pending_request) {
                return;
            }
            if (pending->on_complete) {
                pending->on_complete(result);
            }
        });
    pending->request_id = request_id;
    register_pending_request(request_id, pending);
}

void GeneralUiDrawer::submit_delete_layer_request(
    int layer,
    const std::function<void(const DeleteLayerResult & result)> & on_complete)
{
    if (!delete_layer_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Delete layer service '%s' not ready",
            delete_layer_client_->get_service_name());
        if (on_complete) {
            on_complete(makeUnavailableResult<rm_ui::srv::DeleteLayer>(
                    "Service not available"));
        }
        return;
    }

    auto request = std::make_shared<rm_ui::srv::DeleteLayer::Request>();
    request->layer = static_cast<int8_t>(layer);
    const rclcpp::Time deadline = make_deadline();
    auto pending = std::make_shared<PendingDeleteLayerRequest>(
        layer,
        on_complete,
        deadline);
    pending->description =
        "layer " + std::to_string(layer) + " via " + delete_layer_client_->get_service_name();

    const int64_t request_id = asyncSendRequest<rm_ui::srv::DeleteLayer>(
        delete_layer_client_,
        request,
        [this, pending](const DeleteLayerResult & result) {
            auto pending_request = take_pending_request(pending->request_id);
            if (!pending_request) {
                return;
            }
            if (pending->on_complete) {
                pending->on_complete(result);
            }
        });
    pending->request_id = request_id;
    register_pending_request(request_id, pending);
}

std::string GeneralUiDrawer::build_shape_description(
    const ShapeName & shape_name,
    const std::string & service_name) const
{
    return "shape '" + charArrayToString(shape_name) + "' via " + service_name;
}

rclcpp::Time GeneralUiDrawer::make_deadline() const
{
    return this->get_clock()->now() + rclcpp::Duration::from_seconds(call_service_timeout_);
}

bool GeneralUiDrawer::deadline_expired(const rclcpp::Time & deadline) const
{
    return this->get_clock()->now() >= deadline;
}

std::shared_ptr<GeneralUiDrawer::PendingRequestBase>
GeneralUiDrawer::take_pending_request(int64_t request_id)
{
    std::lock_guard<std::mutex> lock(request_mutex_);
    const auto it = pending_requests_.find(request_id);
    if (it == pending_requests_.end()) {
        return nullptr;
    }
    auto pending_request = it->second;
    pending_requests_.erase(it);
    return pending_request;
}

void GeneralUiDrawer::cleanup_pending_requests()
{
    std::vector<std::shared_ptr<PendingRequestBase> > expired_requests;
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        const auto now = this->get_clock()->now();
        for (auto it = pending_requests_.begin(); it != pending_requests_.end(); ) {
            if (now < it->second->deadline) {
                ++it;
                continue;
            }
            expired_requests.push_back(it->second);
            it = pending_requests_.erase(it);
        }
    }

    for (const auto & pending_request : expired_requests) {
        const bool removed = pending_request->remove_request(*this);
        RCLCPP_ERROR(
            this->get_logger(),
            "Request timeout for %s%s",
            pending_request->description.c_str(),
            removed ? "" : " (response arrived after timeout)");
        pending_request->handle_timeout(*this);
    }
}

void GeneralUiDrawer::dispatch_draw_request(const std::string & shape_key)
{
    rm_ui::srv::DrawShape::Request::SharedPtr request_snapshot;
    DrawRequestOptions options;

    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        auto it = draw_request_states_.find(shape_key);
        if (it == draw_request_states_.end()) {
            return;
        }

        auto & state = it->second;
        if (
            draw_request_in_flight_ ||
            state.in_flight ||
            !state.desired_request ||
            !state.desired_options.has_value())
        {
            return;
        }

        request_snapshot = std::make_shared<rm_ui::srv::DrawShape::Request>(*state.desired_request);
        options = *state.desired_options;
        draw_request_in_flight_ = true;
        state.in_flight = true;
        state.in_flight_request = request_snapshot;
        state.in_flight_options = options;
        state.desired_request.reset();
        state.desired_options.reset();
    }

    if (!draw_shape_client_->service_is_ready()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(),
            *this->get_clock(),
            1000,
            "Draw shape service '%s' not ready",
            draw_shape_client_->get_service_name());
        handle_draw_result(
            shape_key,
            request_snapshot,
            options,
            make_deadline(),
            makeUnavailableResult<rm_ui::srv::DrawShape>("Service not available"));
        return;
    }

    auto pending = std::make_shared<PendingDrawRequest>(
        shape_key,
        request_snapshot->figure_name,
        options,
        make_deadline(),
        make_deadline());
    pending->description = build_shape_description(
        request_snapshot->figure_name,
        draw_shape_client_->get_service_name());

    const int64_t request_id = asyncSendRequest<rm_ui::srv::DrawShape>(
        draw_shape_client_,
        request_snapshot,
        [this, pending, request_snapshot](const DrawShapeResult & result) {
            auto pending_request = take_pending_request(pending->request_id);
            if (!pending_request) {
                return;
            }
            handle_draw_result(
                pending->shape_key,
                request_snapshot,
                pending->options,
                pending->retry_deadline,
                result);
        });
    pending->request_id = request_id;
    register_pending_request(request_id, pending);
}

void GeneralUiDrawer::dispatch_next_draw_request()
{
    std::string next_shape_key;
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        if (draw_request_in_flight_) {
            return;
        }
        for (const auto & entry : draw_request_states_) {
            if (entry.second.in_flight || !entry.second.desired_request) {
                continue;
            }
            next_shape_key = entry.first;
            break;
        }
    }

    if (!next_shape_key.empty()) {
        dispatch_draw_request(next_shape_key);
    }
}

void GeneralUiDrawer::handle_draw_result(
    const std::string & shape_key,
    const rm_ui::srv::DrawShape::Request::SharedPtr & request_snapshot,
    const DrawRequestOptions & options,
    const rclcpp::Time & retry_deadline,
    const DrawShapeResult & result)
{
    const auto finish_with_result = [this, &shape_key](const DrawShapeResult & final_result) {
            finalize_draw_request(shape_key, final_result);
        };

    if (!result.success) {
        if (request_snapshot) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to call draw shape service for shape '%s' in layer %d: %s",
                charArrayToString(request_snapshot->figure_name).c_str(),
                request_snapshot->layer,
                result.message.c_str());
        } else {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to call draw shape service for shape '%s': %s",
                shape_key.c_str(),
                result.message.c_str());
        }
        finish_with_result(result);
        return;
    }

    if (result.response.success) {
        if (request_snapshot) {
            RCLCPP_DEBUG(
                this->get_logger(),
                "Successfully called draw shape service for shape '%s' in layer %d",
                charArrayToString(request_snapshot->figure_name).c_str(),
                request_snapshot->layer);
        }
        finish_with_result(result);
        return;
    }

    if (request_snapshot) {
        RCLCPP_ERROR(
            this->get_logger(),
            "Draw shape service returned unsuccessful response for shape '%s' in layer %d: %s",
            charArrayToString(request_snapshot->figure_name).c_str(),
            request_snapshot->layer,
            result.response.message.c_str());
    }

    bool should_retry = false;
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        auto it = draw_request_states_.find(shape_key);
        if (it != draw_request_states_.end()) {
            draw_request_in_flight_ = false;
            it->second.in_flight = false;
            it->second.in_flight_request.reset();
            it->second.in_flight_options.reset();
            should_retry =
                options.auto_resolve_conflicts &&
                !deadline_expired(retry_deadline);
            if (should_retry && request_snapshot) {
                it->second.desired_request =
                    std::make_shared<rm_ui::srv::DrawShape::Request>(*request_snapshot);
                it->second.desired_options = options;
            }
        }
    }

    if (!should_retry) {
        finish_with_result(result);
        return;
    }

    if (request_snapshot) {
        RCLCPP_INFO(
            this->get_logger(),
            "Attempting to resolve potential name conflict for shape '%s'",
            charArrayToString(request_snapshot->figure_name).c_str());
    }

    submit_delete_shape_request(
        request_snapshot ? request_snapshot->figure_name : ShapeName{},
        retry_deadline,
        [this, shape_key](const DeleteShapeResult & delete_result) {
            handle_delete_for_conflict_result(shape_key, delete_result);
        });
}

void GeneralUiDrawer::handle_delete_for_conflict_result(
    const std::string & shape_key,
    const DeleteShapeResult & result)
{
    DrawShapeResult failure_result{
        result.success,
        result.message,
        rm_ui::srv::DrawShape::Response{}};

    if (result.success && result.response.success) {
        RCLCPP_INFO(
            this->get_logger(),
            "Successfully deleted potentially conflicting shape '%s', retrying draw shape service",
            shape_key.c_str());
        dispatch_draw_request(shape_key);
        return;
    }

    if (!result.success) {
        failure_result.message = result.message;
    } else {
        failure_result.success = true;
        failure_result.response.success = false;
        failure_result.response.message = result.response.message;
    }

    finalize_draw_request(shape_key, failure_result);
}

void GeneralUiDrawer::finalize_draw_request(
    const std::string & shape_key,
    const DrawShapeResult & result)
{
    std::optional<DrawRequestOptions> completed_options;
    bool should_dispatch = false;

    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        auto it = draw_request_states_.find(shape_key);
        if (it == draw_request_states_.end()) {
            return;
        }

        auto & state = it->second;
        if (state.in_flight_options.has_value()) {
            completed_options = state.in_flight_options;
        }
        draw_request_in_flight_ = false;
        state.in_flight = false;
        state.in_flight_request.reset();
        state.in_flight_options.reset();

        should_dispatch = static_cast<bool>(state.desired_request);
        if (!should_dispatch) {
            draw_request_states_.erase(it);
        }
    }

    if (completed_options && completed_options->on_complete) {
        completed_options->on_complete(result);
    }

    if (should_dispatch) {
        dispatch_draw_request(shape_key);
        return;
    }

    dispatch_next_draw_request();
}

} // namespace rm26_ui_hub
