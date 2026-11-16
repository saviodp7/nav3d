#include "nav3d_behavior_tree/plugins/action/get_current_pose_action.hpp"

#include "nav3d_util/robot_utils.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

GetCurrentPoseAction::GetCurrentPoseAction(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::ActionNodeBase(name, conf) {
    auto node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    node->get_parameter("transform_tolerance", m_transform_tolerance);
    m_global_frame = BT::deconflictPortAndParamFrame<std::string>(node, "global_frame", this);
    m_robot_base_frame = BT::deconflictPortAndParamFrame<std::string>(node, "robot_base_frame", this);
}

BT::NodeStatus GetCurrentPoseAction::tick() {
    setStatus(BT::NodeStatus::RUNNING);

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_tf, m_global_frame, m_robot_base_frame, m_transform_tolerance)) {
        RCLCPP_WARN(config().blackboard->get<rclcpp::Node::SharedPtr>("node")->get_logger(),
                    "Current robot pose is not available.");
        return BT::NodeStatus::FAILURE;
    }

    setOutput("current_pose", current_pose);
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::GetCurrentPoseAction>("GetCurrentPose"); }