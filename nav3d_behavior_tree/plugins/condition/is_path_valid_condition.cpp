#include "nav3d_behavior_tree/plugins/condition/is_path_valid_condition.hpp"

#include <chrono>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

IsPathValidCondition::IsPathValidCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_client = m_node->create_client<nav3d_msgs::srv::IsPathValid>(m_service_name);

    m_server_timeout = config().blackboard->get<std::chrono::milliseconds>("server_timeout");
    getInput<std::chrono::milliseconds>("server_timeout", m_server_timeout);
}

BT::NodeStatus IsPathValidCondition::tick() {
    nav_msgs::msg::Path path;
    if (!getInput("path", path)) {
        return BT::NodeStatus::FAILURE;
    }

    std::string service_name = m_service_name;
    getInput("service_name", service_name);
    if (service_name != m_service_name) {
        m_service_name = std::move(service_name);
        m_client = m_node->create_client<nav3d_msgs::srv::IsPathValid>(m_service_name);
    }

    auto request = std::make_shared<nav3d_msgs::srv::IsPathValid::Request>();
    request->path = path;

    auto future = m_client->async_send_request(request);

    if (rclcpp::spin_until_future_complete(m_node, future, m_server_timeout) == rclcpp::FutureReturnCode::SUCCESS) {
        if (future.get()->is_valid) {
            return BT::NodeStatus::SUCCESS;
        }
    }

    return BT::NodeStatus::FAILURE;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::IsPathValidCondition>("IsPathValid"); }