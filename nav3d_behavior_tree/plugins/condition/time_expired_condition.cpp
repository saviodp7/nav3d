#include "nav3d_behavior_tree/plugins/condition/time_expired_condition.hpp"

#include "behaviortree_cpp/condition_node.h"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

TimeExpiredCondition::TimeExpiredCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_period(1.0) {}

void TimeExpiredCondition::initialize() {
    getInput("seconds", m_period);
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_start = m_node->now();
}

BT::NodeStatus TimeExpiredCondition::tick() {
    const bool was_active = BT::isStatusActive(status());
    if (!was_active) {
        initialize();
        m_start = m_node->now();
        return BT::NodeStatus::FAILURE;
    }

    const double seconds = (m_node->now() - m_start).seconds();

    if (seconds < m_period) {
        return BT::NodeStatus::FAILURE;
    }

    m_start = m_node->now();
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::TimeExpiredCondition>("TimeExpired"); }