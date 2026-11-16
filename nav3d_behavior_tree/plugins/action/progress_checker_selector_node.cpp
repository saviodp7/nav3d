#include "nav3d_behavior_tree/plugins/action/progress_checker_selector_node.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using std::placeholders::_1;

ProgressCheckerSelector::ProgressCheckerSelector(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::SyncActionNode(name, conf) {
    initialize();
}

void ProgressCheckerSelector::initialize() { createROSInterfaces(); }

void ProgressCheckerSelector::createROSInterfaces() {
    std::string topic_new;
    getInput("topic_name", topic_new);
    if (topic_new != m_topic_name || !m_progress_checker_selector_sub) {
        m_topic_name = topic_new;
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.transient_local().reliable();

        m_progress_checker_selector_sub = m_node->create_subscription<std_msgs::msg::String>(
            m_topic_name, qos, std::bind(&ProgressCheckerSelector::callbackProgressCheckerSelect, this, _1));
    }
}

BT::NodeStatus ProgressCheckerSelector::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    rclcpp::spin_some(m_node);

    if (m_last_selected_progress_checker.empty()) {
        std::string default_progress_checker;
        getInput("default_progress_checker", default_progress_checker);
        if (default_progress_checker.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        m_last_selected_progress_checker = default_progress_checker;
    }

    setOutput("selected_progress_checker", m_last_selected_progress_checker);
    return BT::NodeStatus::SUCCESS;
}

void ProgressCheckerSelector::callbackProgressCheckerSelect(const std_msgs::msg::String::SharedPtr msg) {
    m_last_selected_progress_checker = msg->data;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::ProgressCheckerSelector>("ProgressCheckerSelector");
}