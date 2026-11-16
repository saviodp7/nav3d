#include "nav3d_behavior_tree/plugins/condition/path_expiring_timer_condition.hpp"

#include "behaviortree_cpp/condition_node.h"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

PathExpiringTimerCondition::PathExpiringTimerCondition(const std::string& condition_name,
                                                       const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_period(1.0), m_first_time(true) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::NodeStatus PathExpiringTimerCondition::tick() {
    if (m_first_time) {
        getInput("seconds", m_period);
        getInput("path", m_prev_path);
        m_first_time = false;
        m_start = m_node->now();
        return BT::NodeStatus::FAILURE;
    }

    nav_msgs::msg::Path path;
    getInput("path", path);

    if (m_prev_path != path) {
        m_prev_path = path;
        m_start = m_node->now();
    }

    auto elapsed = m_node->now() - m_start;
    const double seconds = elapsed.seconds();

    if (seconds < m_period) {
        return BT::NodeStatus::FAILURE;
    }

    m_start = m_node->now();
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::PathExpiringTimerCondition>("PathExpiringTimer");
}