#pragma once

#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <utility>

namespace nav3d_util {

template <class ServiceT, typename NodeT = rclcpp::Node::SharedPtr> class ServiceClient {
  public:
    using RequestType = typename ServiceT::Request;
    using ResponseType = typename ServiceT::Response;
    using SharedPtr = std::shared_ptr<ServiceClient<ServiceT, NodeT>>;

    explicit ServiceClient(const std::string& service_name, const NodeT& provided_node,
                           bool use_internal_executor = false)
        : m_service_name(service_name), m_node(provided_node), m_use_internal_executor(use_internal_executor) {
        if (m_use_internal_executor) {
            m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
            m_callback_group_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
            m_callback_group_executor->add_callback_group(m_callback_group, m_node->get_node_base_interface());
        }

        m_client =
            m_node->template create_client<ServiceT>(m_service_name, rclcpp::SystemDefaultsQoS(), m_callback_group);
    }

    ~ServiceClient() {
        if (m_use_internal_executor && m_callback_group_executor && m_callback_group) {
            m_callback_group_executor->remove_callback_group(m_callback_group);
        }
    }

    typename ResponseType::SharedPtr invoke(typename RequestType::SharedPtr& request,
                                            const std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1)) {
        while (!m_client->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                throw std::runtime_error(m_service_name + " service client: interrupted while waiting for service");
            }
            RCLCPP_INFO(m_node->get_logger(), "%s service client: waiting for service to appear...",
                        m_service_name.c_str());
        }

        RCLCPP_DEBUG(m_node->get_logger(), "%s service client: send async request", m_service_name.c_str());

        auto future_result = m_client->async_send_request(request);

        if (spin_until_complete(future_result, timeout) != rclcpp::FutureReturnCode::SUCCESS) {
            m_client->remove_pending_request(future_result);
            throw std::runtime_error(m_service_name + " service client: async_send_request failed");
        }

        return future_result.get();
    }

    bool invoke(typename RequestType::SharedPtr& request, typename ResponseType::SharedPtr& response) {
        while (!m_client->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
                throw std::runtime_error(m_service_name + " service client: interrupted while waiting for service");
            }
            RCLCPP_INFO(m_node->get_logger(), "%s service client: waiting for service to appear...",
                        m_service_name.c_str());
        }

        RCLCPP_DEBUG(m_node->get_logger(), "%s service client: send async request", m_service_name.c_str());

        auto future_result = m_client->async_send_request(request);

        if (spin_until_complete(future_result) != rclcpp::FutureReturnCode::SUCCESS) {
            m_client->remove_pending_request(future_result);
            return false;
        }

        response = future_result.get();
        return static_cast<bool>(response);
    }

    std::shared_future<typename ResponseType::SharedPtr> async_call(typename RequestType::SharedPtr& request) {
        return m_client->async_send_request(request).share();
    }

    template <typename CallbackT> void async_call(typename RequestType::SharedPtr request, CallbackT&& callback) {
        m_client->async_send_request(std::move(request), std::forward<CallbackT>(callback));
    }

    bool wait_for_service(const std::chrono::nanoseconds timeout = std::chrono::nanoseconds::max()) {
        return m_client->wait_for_service(timeout);
    }

    template <typename FutureT>
    rclcpp::FutureReturnCode
    spin_until_complete(const FutureT& future, const std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1)) {
        if (m_use_internal_executor) {
            return m_callback_group_executor->spin_until_future_complete(future, timeout);
        }
        return rclcpp::spin_until_future_complete(m_node, future, timeout);
    }

    const std::string& getServiceName() const { return m_service_name; }

  protected:
    std::string m_service_name;
    NodeT m_node;
    rclcpp::CallbackGroup::SharedPtr m_callback_group{nullptr};
    rclcpp::executors::SingleThreadedExecutor::SharedPtr m_callback_group_executor;
    typename rclcpp::Client<ServiceT>::SharedPtr m_client;
    bool m_use_internal_executor{false};
};

} // namespace nav3d_util
