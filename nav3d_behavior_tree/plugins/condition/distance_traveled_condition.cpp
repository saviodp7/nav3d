#include "nav3d_behavior_tree/plugins/condition/distance_traveled_condition.hpp"

#include "nav3d_util/geometry_utils.hpp"
#include "nav3d_util/robot_utils.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

DistanceTraveledCondition::DistanceTraveledCondition(const std::string& condition_name,
                                                     const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_distance(1.0), m_transform_tolerance(0.1) {}

void DistanceTraveledCondition::initialize() {
    getInput("distance", m_distance);

    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    m_node->get_parameter("transform_tolerance", m_transform_tolerance);

    m_global_frame = BT::deconflictPortAndParamFrame<std::string>(m_node, "global_frame", this);
    m_robot_base_frame = BT::deconflictPortAndParamFrame<std::string>(m_node, "robot_base_frame", this);
}

BT::NodeStatus DistanceTraveledCondition::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
        if (!nav3d_util::getCurrentPose(m_start_pose, *m_tf, m_global_frame, m_robot_base_frame,
                                        m_transform_tolerance)) {
            RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
        }
        return BT::NodeStatus::FAILURE;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_tf, m_global_frame, m_robot_base_frame, m_transform_tolerance)) {
        RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
        return BT::NodeStatus::FAILURE;
    }

    const double travelled = nav3d_util::geometry_utils::euclidean_distance(m_start_pose.pose, current_pose.pose);

    if (travelled < m_distance) {
        return BT::NodeStatus::FAILURE;
    }

    m_start_pose = current_pose;
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::DistanceTraveledCondition>("DistanceTraveled");
}