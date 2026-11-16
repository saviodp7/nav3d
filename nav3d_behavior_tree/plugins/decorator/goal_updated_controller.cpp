#include "nav3d_behavior_tree/plugins/decorator/goal_updated_controller.hpp"

#include "behaviortree_cpp/decorator_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <string>

namespace nav3d_behavior_tree {

GoalUpdatedController::GoalUpdatedController(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf) {}

BT::NodeStatus GoalUpdatedController::tick() {
    if (!BT::isStatusActive(status())) {
        BT::getInputOrBlackboard("goals", m_goals);
        BT::getInputOrBlackboard("goal", m_goal);
        m_goal_was_updated = true;
    }

    setStatus(BT::NodeStatus::RUNNING);

    nav_msgs::msg::Goals current_goals;
    BT::getInputOrBlackboard("goals", current_goals);
    geometry_msgs::msg::PoseStamped current_goal;
    BT::getInputOrBlackboard("goal", current_goal);

    if (m_goal != current_goal || m_goals != current_goals) {
        m_goal = current_goal;
        m_goals = current_goals;
        m_goal_was_updated = true;
    }

    if ((child_node_->status() == BT::NodeStatus::RUNNING) || m_goal_was_updated) {
        m_goal_was_updated = false;
        return child_node_->executeTick();
    }

    return status();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::GoalUpdatedController>("GoalUpdatedController");
}