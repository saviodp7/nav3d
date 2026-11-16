#include "nav3d_lifecycle_manager/lifecycle_manager_client.hpp"

#include <memory>
#include <string>

namespace nav3d_lifecycle_manager {

LifecycleManagerClient::LifecycleManagerClient(const std::string& name, std::shared_ptr<rclcpp::Node> parent_node) {
    m_manage_service_name = name + std::string("/manage_nodes");
    m_active_service_name = name + std::string("/is_active");

    m_node = parent_node;

    m_manager_client = std::make_shared<nav3d_util::ServiceClient<ManageLifecycleNodes>>(m_manage_service_name, m_node);
    m_is_active_client =
        std::make_shared<nav3d_util::ServiceClient<std_srvs::srv::Trigger>>(m_active_service_name, m_node);
}

bool LifecycleManagerClient::startup(const std::chrono::nanoseconds timeout) {
    return callService(ManageLifecycleNodes::Request::STARTUP, timeout);
}

bool LifecycleManagerClient::shutdown(const std::chrono::nanoseconds timeout) {
    return callService(ManageLifecycleNodes::Request::SHUTDOWN, timeout);
}

bool LifecycleManagerClient::pause(const std::chrono::nanoseconds timeout) {
    return callService(ManageLifecycleNodes::Request::PAUSE, timeout);
}

bool LifecycleManagerClient::resume(const std::chrono::nanoseconds timeout) {
    return callService(ManageLifecycleNodes::Request::RESUME, timeout);
}

bool LifecycleManagerClient::reset(const std::chrono::nanoseconds timeout) {
    return callService(ManageLifecycleNodes::Request::RESET, timeout);
}

SystemStatus LifecycleManagerClient::is_active(const std::chrono::nanoseconds timeout) {
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();

    RCLCPP_DEBUG(m_node->get_logger(), "Waiting for the %s service...", m_active_service_name.c_str());

    if (!m_is_active_client->wait_for_service(std::chrono::seconds(1))) {
        return SystemStatus::TIMEOUT;
    }

    RCLCPP_DEBUG(m_node->get_logger(), "Sending %s request", m_active_service_name.c_str());

    try {
        auto response = m_is_active_client->invoke(request, timeout);
        return response->success ? SystemStatus::ACTIVE : SystemStatus::INACTIVE;
    } catch (std::runtime_error&) {
        return SystemStatus::TIMEOUT;
    }
}

bool LifecycleManagerClient::callService(uint8_t command, const std::chrono::nanoseconds timeout) {
    auto request = std::make_shared<ManageLifecycleNodes::Request>();
    request->command = command;

    RCLCPP_DEBUG(m_node->get_logger(), "Waiting for the %s service...", m_manage_service_name.c_str());

    while (!m_manager_client->wait_for_service(timeout)) {
        if (!rclcpp::ok()) {
            RCLCPP_ERROR(m_node->get_logger(), "Client interrupted while waiting for service to appear");
            return false;
        }
        RCLCPP_DEBUG(m_node->get_logger(), "Waiting for service to appear...");
    }

    RCLCPP_DEBUG(m_node->get_logger(), "Sending %s request", m_manage_service_name.c_str());

    try {
        auto response = m_manager_client->invoke(request, timeout);
        return response->success;
    } catch (std::runtime_error&) {
        return false;
    }
}

} // namespace nav3d_lifecycle_manager