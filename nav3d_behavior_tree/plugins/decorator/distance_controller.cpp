#include "nav3d_behavior_tree/plugins/decorator/distance_controller.hpp"

#include "behaviortree_cpp/decorator_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_util/geometry_utils.hpp"
#include "nav3d_util/robot_utils.hpp"
#include "tf2_ros/buffer.h"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

DistanceController::DistanceController(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf), m_distance(1.0), m_first_time(false) {
    getInput("distance", m_distance);
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    m_node->get_parameter("transform_tolerance", m_transform_tolerance);

    m_global_frame = BT::deconflictPortAndParamFrame<std::string>(m_node, "global_frame", this);
    m_robot_base_frame = BT::deconflictPortAndParamFrame<std::string>(m_node, "robot_base_frame", this);
}

inline BT::NodeStatus DistanceController::tick() {
    if (!BT::isStatusActive(status())) {
        if (!nav3d_util::getCurrentPose(m_start_pose, *m_tf, m_global_frame, m_robot_base_frame,
                                        m_transform_tolerance)) {
            RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
            return BT::NodeStatus::FAILURE;
        }
        m_first_time = true;
    }

    setStatus(BT::NodeStatus::RUNNING);

    geometry_msgs::msg::PoseStamped current_pose;
    if (!nav3d_util::getCurrentPose(current_pose, *m_tf, m_global_frame, m_robot_base_frame, m_transform_tolerance)) {
        RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
        return BT::NodeStatus::FAILURE;
    }

    auto travelled = nav3d_util::geometry_utils::euclidean_distance(m_start_pose.pose, current_pose.pose);

    if (m_first_time || (child_node_->status() == BT::NodeStatus::RUNNING) || travelled >= m_distance) {
        m_first_time = false;
        const BT::NodeStatus child_state = child_node_->executeTick();

        switch (child_state) {
        case BT::NodeStatus::SKIPPED:
        case BT::NodeStatus::RUNNING:
            return child_state;

        case BT::NodeStatus::SUCCESS:
            if (!nav3d_util::getCurrentPose(m_start_pose, *m_tf, m_global_frame, m_robot_base_frame,
                                            m_transform_tolerance)) {
                RCLCPP_DEBUG(m_node->get_logger(), "Current robot pose is not available.");
                return BT::NodeStatus::FAILURE;
            }
            return BT::NodeStatus::SUCCESS;

        case BT::NodeStatus::FAILURE:
        default:
            return BT::NodeStatus::FAILURE;
        }
    }

    return status();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::DistanceController>("DistanceController"); }