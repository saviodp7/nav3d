#include "nav3d_behavior_tree/plugins/action/goal_checker_selector_node.hpp"

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using std::placeholders::_1;

GoalCheckerSelector::GoalCheckerSelector(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::SyncActionNode(name, conf) {
    initialize();
}

void GoalCheckerSelector::initialize() { createROSInterfaces(); }

void GoalCheckerSelector::createROSInterfaces() {
    std::string topic_new;
    getInput("topic_name", topic_new);
    if (topic_new != m_topic_name || !m_goal_checker_selector_sub) {
        m_topic_name = topic_new;
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

        rclcpp::QoS qos(rclcpp::KeepLast(1));
        qos.transient_local().reliable();

        m_goal_checker_selector_sub = m_node->create_subscription<std_msgs::msg::String>(
            m_topic_name, qos, std::bind(&GoalCheckerSelector::callbackGoalCheckerSelect, this, _1));
    }
}

BT::NodeStatus GoalCheckerSelector::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    rclcpp::spin_some(m_node);

    if (m_last_selected_goal_checker.empty()) {
        std::string default_goal_checker;
        getInput("default_goal_checker", default_goal_checker);
        if (default_goal_checker.empty()) {
            return BT::NodeStatus::FAILURE;
        }
        m_last_selected_goal_checker = default_goal_checker;
    }

    setOutput("selected_goal_checker", m_last_selected_goal_checker);
    return BT::NodeStatus::SUCCESS;
}

void GoalCheckerSelector::callbackGoalCheckerSelect(const std_msgs::msg::String::SharedPtr msg) {
    m_last_selected_goal_checker = msg->data;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::GoalCheckerSelector>("GoalCheckerSelector");
}