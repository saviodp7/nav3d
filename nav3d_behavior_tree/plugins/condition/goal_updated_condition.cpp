#include "nav3d_behavior_tree/plugins/condition/goal_updated_condition.hpp"

#include <string>
#include <vector>

namespace nav3d_behavior_tree {

GoalUpdatedCondition::GoalUpdatedCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf) {}

BT::NodeStatus GoalUpdatedCondition::tick() {
    const bool was_active = BT::isStatusActive(status());
    if (!was_active) {
        BT::getInputOrBlackboard("goals", m_goals);
        BT::getInputOrBlackboard("goal", m_goal);
        return BT::NodeStatus::FAILURE;
    }

    nav_msgs::msg::Goals current_goals;
    geometry_msgs::msg::PoseStamped current_goal;
    BT::getInputOrBlackboard("goals", current_goals);
    BT::getInputOrBlackboard("goal", current_goal);

    if (m_goal != current_goal || m_goals != current_goals) {
        m_goal = current_goal;
        m_goals = current_goals;
        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::FAILURE;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::GoalUpdatedCondition>("GoalUpdated"); }