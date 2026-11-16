#include "nav3d_behavior_tree/plugins/action/smoother_selector_node.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using std::placeholders::_1;

SmootherSelector::SmootherSelector(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::SyncActionNode(name, conf) {
    initialize();
    m_callback_group_executor.spin_some(std::chrono::nanoseconds(1));
}

void SmootherSelector::initialize() { createROSInterfaces(); }

void SmootherSelector::createROSInterfaces() {
    std::string topic_new;
    getInput("topic_name", topic_new);
    if (topic_new != m_topic_name || !m_smoother_selector_sub) {
        m_topic_name = topic_new;
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());

        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.transient_local().reliable();

        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_smoother_selector_sub = m_node->create_subscription<std_msgs::msg::String>(
            m_topic_name, qos, std::bind(&SmootherSelector::callbackSmootherSelect, this, _1), sub_option);
    }
}

BT::NodeStatus SmootherSelector::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    m_callback_group_executor.spin_some();

    if (m_last_selected_smoother.empty()) {
        std::string default_smoother;
        getInput("default_smoother", default_smoother);
        if (default_smoother.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        m_last_selected_smoother = default_smoother;
    }

    setOutput("selected_smoother", m_last_selected_smoother);
    return BT::NodeStatus::SUCCESS;
}

void SmootherSelector::callbackSmootherSelect(const std_msgs::msg::String::SharedPtr msg) {
    m_last_selected_smoother = msg->data;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::SmootherSelector>("SmootherSelector"); }