#include "nav3d_util/lifecycle_service_client.hpp"

#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"

#include <chrono>
#include <memory>
#include <string>

using nav3d_util::generate_internal_node;
using std::string;
using std::chrono::milliseconds;
using namespace std::chrono_literals;

namespace nav3d_util {

LifecycleServiceClient::LifecycleServiceClient(const string& lifecycle_node_name)
    : m_node(generate_internal_node(lifecycle_node_name + "_lifecycle_client")),
      m_change_state(lifecycle_node_name + "/change_state", m_node, true),
      m_get_state(lifecycle_node_name + "/get_state", m_node, true) {
    rclcpp::Rate r(20);
    while (!m_get_state.wait_for_service(2s)) {
        RCLCPP_INFO(m_node->get_logger(), "Waiting for service %s...", m_get_state.getServiceName().c_str());
        r.sleep();
    }
}

LifecycleServiceClient::LifecycleServiceClient(const string& lifecycle_node_name, rclcpp::Node::SharedPtr parent_node)
    : m_node(std::move(parent_node)), m_change_state(lifecycle_node_name + "/change_state", m_node, true),
      m_get_state(lifecycle_node_name + "/get_state", m_node, true) {
    rclcpp::Rate r(20);
    while (!m_get_state.wait_for_service(2s)) {
        RCLCPP_INFO(m_node->get_logger(), "Waiting for service %s...", m_get_state.getServiceName().c_str());
        r.sleep();
    }
}

bool LifecycleServiceClient::change_state(const uint8_t transition, const milliseconds transition_timeout,
                                          const milliseconds wait_for_service_timeout) {
    if (!m_change_state.wait_for_service(wait_for_service_timeout)) {
        throw std::runtime_error("change_state service is not available!");
    }

    auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
    request->transition.id = transition;

    if (transition_timeout > 0ms) {
        auto response = m_change_state.invoke(request, transition_timeout);
        return response.get();
    }

    auto response = std::make_shared<lifecycle_msgs::srv::ChangeState::Response>();
    return m_change_state.invoke(request, response);
}

uint8_t LifecycleServiceClient::get_state(const milliseconds timeout) {
    if (!m_get_state.wait_for_service(timeout)) {
        throw std::runtime_error("get_state service is not available!");
    }

    auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    auto result = m_get_state.invoke(request, timeout);
    return result->current_state.id;
}

} // namespace nav3d_util
