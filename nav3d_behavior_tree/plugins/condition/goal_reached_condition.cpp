#include "nav3d_behavior_tree/plugins/condition/goal_reached_condition.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_util/node_utils.hpp"
#include "nav3d_util/robot_utils.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

GoalReachedCondition::GoalReachedCondition(const std::string& condition_name, const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf) {
    auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_robot_base_frame = BT::deconflictPortAndParamFrame<std::string>(node, "robot_base_frame", this);
}

GoalReachedCondition::~GoalReachedCondition() { cleanup(); }

void GoalReachedCondition::initialize() {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

    nav3d_util::declare_parameter_if_not_declared(m_node, "goal_reached_tolerance_m", rclcpp::ParameterValue(0.25));
    m_node->get_parameter_or<double>("goal_reached_tolerance_m", m_goal_reached_tolerance_m, 0.25);

    m_tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    m_node->get_parameter("transform_tolerance", m_transform_tolerance);
}

BT::NodeStatus GoalReachedCondition::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    return isGoalReached() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

bool GoalReachedCondition::isGoalReached() {
    geometry_msgs::msg::PoseStamped goal;
    getInput("goal", goal);

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_tf, goal.header.frame_id, m_robot_base_frame,
                                    m_transform_tolerance)) {
        RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
        return false;
    }

    const double dx = goal.pose.position.x - current_pose.pose.position.x;
    const double dy = goal.pose.position.y - current_pose.pose.position.y;
    return (dx * dx + dy * dy) <= (m_goal_reached_tolerance_m * m_goal_reached_tolerance_m);
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::GoalReachedCondition>("GoalReached"); }