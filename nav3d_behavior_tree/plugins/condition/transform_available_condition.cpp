#include "nav3d_behavior_tree/plugins/condition/transform_available_condition.hpp"

#include "rclcpp/rclcpp.hpp"
#include "tf2/time.hpp"
#include "tf2_ros/buffer.h"

#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals; // NOLINT

namespace nav3d_behavior_tree {

TransformAvailableCondition::TransformAvailableCondition(const std::string& condition_name,
                                                         const BT::NodeConfiguration& conf)
    : BT::ConditionNode(condition_name, conf), m_was_found(false) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    m_tf = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
}

TransformAvailableCondition::~TransformAvailableCondition() {
    RCLCPP_DEBUG(m_node->get_logger(), "Shutting down TransformAvailableCondition BT node");
}

void TransformAvailableCondition::initialize() {
    getInput("child", m_child_frame);
    getInput("parent", m_parent_frame);

    if (m_child_frame.empty() || m_parent_frame.empty()) {
        RCLCPP_FATAL(m_node->get_logger(), "Child frame (%s) or parent frame (%s) were empty.", m_child_frame.c_str(),
                     m_parent_frame.c_str());
        throw std::runtime_error("TransformAvailableCondition: Child or parent frames not provided!");
    }

    RCLCPP_DEBUG(m_node->get_logger(), "Initialized an TransformAvailableCondition BT node");
}

BT::NodeStatus TransformAvailableCondition::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    if (m_was_found) {
        return BT::NodeStatus::SUCCESS;
    }

    std::string tf_error;
    const bool found = m_tf->canTransform(m_child_frame, m_parent_frame, tf2::TimePointZero, &tf_error);

    if (found) {
        m_was_found = true;
        return BT::NodeStatus::SUCCESS;
    }

    RCLCPP_INFO(m_node->get_logger(), "Transform from %s to %s was not found, tf error: %s", m_child_frame.c_str(),
                m_parent_frame.c_str(), tf_error.c_str());

    return BT::NodeStatus::FAILURE;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::TransformAvailableCondition>("TransformAvailable");
}