#ifndef RM26_UI_HUB_UI_HUB_HPP
#define RM26_UI_HUB_UI_HUB_HPP

#include <rm_ui/srv/delete_layer.hpp>
#include <rm_ui/srv/delete_shape.hpp>
#include <rm_ui/srv/draw_shape.hpp>

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace rm26_ui_hub
{

template<typename ServiceT>
struct ServiceCallResult
{
    bool success;
    std::string message;
    typename ServiceT::Response response;
};

template<typename ServiceT>
using ServiceResultCallback =
    std::function<void (const ServiceCallResult<ServiceT> & result)>;

template<typename ServiceT, typename CallbackT>
int64_t asyncSendRequest(
    const typename rclcpp::Client<ServiceT>::SharedPtr & client,
    const typename ServiceT::Request::SharedPtr & request,
    CallbackT && callback)
{
    typename rclcpp::Client<ServiceT>::CallbackType wrapped_callback =
        [cb = std::forward<CallbackT>(callback)](
        typename rclcpp::Client<ServiceT>::SharedFuture future) mutable
        {
            try {
                cb(ServiceCallResult<ServiceT>{true, "", *(future.get())});
            } catch (const std::exception & e) {
                cb(ServiceCallResult<ServiceT>{
                    false,
                    e.what(),
                    typename ServiceT::Response{}});
            }
        };

    return client->async_send_request(request, std::move(wrapped_callback)).request_id;
}

template<typename ServiceT>
ServiceCallResult<ServiceT> makeTimeoutResult(const std::string & message)
{
    return {false, message, typename ServiceT::Response{}};
}

template<typename ServiceT>
ServiceCallResult<ServiceT> makeUnavailableResult(const std::string & message)
{
    return {false, message, typename ServiceT::Response{}};
}

template<typename ServiceT>
rclcpp::Time serviceDeadlineFromNow(
    const std::shared_ptr<rclcpp::Node> & node,
    const std::chrono::duration<double> timeout)
{
    return node->get_clock()->now() + rclcpp::Duration::from_seconds(timeout.count());
}

}

#endif // RM26_UI_HUB_UI_HUB_HPP
