#include "nav3d_behavior_tree/plugins/action/controller_selector_node.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using std::placeholders::_1;

ControllerSelector::ControllerSelector(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::SyncActionNode(name, conf) {
    initialize();
    m_callback_group_executor.spin_some(std::chrono::nanoseconds(1));
}

void ControllerSelector::initialize() { createROSInterfaces(); }

void ControllerSelector::createROSInterfaces() {
    std::string topic_new;
    getInput("topic_name", topic_new);
    if (topic_new != m_topic_name || !m_controller_selector_sub) {
        m_topic_name = topic_new;
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());

        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.transient_local().reliable();

        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_controller_selector_sub = m_node->create_subscription<std_msgs::msg::String>(
            m_topic_name, qos, std::bind(&ControllerSelector::callbackControllerSelect, this, _1), sub_option);
    }
}

BT::NodeStatus ControllerSelector::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    m_callback_group_executor.spin_some();

    if (m_last_selected_controller.empty()) {
        std::string default_controller;
        getInput("default_controller", default_controller);
        if (default_controller.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        m_last_selected_controller = default_controller;
    }

    setOutput("selected_controller", m_last_selected_controller);
    return BT::NodeStatus::SUCCESS;
}

void ControllerSelector::callbackControllerSelect(const std_msgs::msg::String::SharedPtr msg) {
    m_last_selected_controller = msg->data;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::ControllerSelector>("ControllerSelector"); }