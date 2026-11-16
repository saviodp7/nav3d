#include "nav3d_behavior_tree/plugins/condition/globally_updated_goal_condition.hpp"

#include <string>
#include <vector>

namespace nav3d_behavior_tree {

GloballyUpdatedGoalCondition::GloballyUpdatedGoalCondition(const std::string& condition_name,
                                                           const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), first_time(true) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
}

BT::NodeStatus GloballyUpdatedGoalCondition::tick() {
    if (first_time) {
        first_time = false;
        BT::getInputOrBlackboard("goals", m_goals);
        BT::getInputOrBlackboard("goal", m_goal);
        return BT::NodeStatus::SUCCESS;
    }

    nav_msgs::msg::Goals current_goals;
    BT::getInputOrBlackboard("goals", current_goals);
    geometry_msgs::msg::PoseStamped current_goal;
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
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::GloballyUpdatedGoalCondition>("GlobalUpdatedGoal");
}