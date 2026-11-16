#include "nav3d_behavior_tree/plugins/control/recovery_node.hpp"

#include <string>

namespace nav3d_behavior_tree {

RecoveryNode::RecoveryNode(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::ControlNode::ControlNode(name, conf), m_current_child_idx(0), m_number_of_retries(1), m_retry_count(0) {}

BT::NodeStatus RecoveryNode::tick() {
    getInput("number_of_retries", m_number_of_retries);
    const unsigned children_count = children_nodes_.size();

    if (children_count != 2) {
        throw BT::BehaviorTreeException("Recovery Node '" + name() + "' must only have 2 children.");
    }

    setStatus(BT::NodeStatus::RUNNING);

    while (m_current_child_idx < children_count && m_retry_count <= m_number_of_retries) {
        TreeNode* child_node = children_nodes_[m_current_child_idx];
        const BT::NodeStatus child_status = child_node->executeTick();

        if (m_current_child_idx == 0) {
            switch (child_status) {
            case BT::NodeStatus::SKIPPED:
                halt();
                return BT::NodeStatus::SKIPPED;

            case BT::NodeStatus::SUCCESS:
                ControlNode::haltChild(1);
                halt();
                return BT::NodeStatus::SUCCESS;

            case BT::NodeStatus::RUNNING:
                return BT::NodeStatus::RUNNING;

            case BT::NodeStatus::FAILURE:
                if (m_retry_count < m_number_of_retries) {
                    ControlNode::haltChild(0);
                    m_current_child_idx++;
                    break;
                } else {
                    halt();
                    return BT::NodeStatus::FAILURE;
                }

            default:
                throw BT::LogicError("A child node must never return IDLE");
            }

        } else if (m_current_child_idx == 1) {
            switch (child_status) {
            case BT::NodeStatus::SKIPPED:
                m_current_child_idx = 0;
                ControlNode::haltChild(1);
                return BT::NodeStatus::FAILURE;

            case BT::NodeStatus::RUNNING:
                return child_status;

            case BT::NodeStatus::SUCCESS:
                ControlNode::haltChild(1);
                m_retry_count++;
                m_current_child_idx = 0;
                break;

            case BT::NodeStatus::FAILURE:
                halt();
                return BT::NodeStatus::FAILURE;

            default:
                throw BT::LogicError("A child node must never return IDLE");
            }
        }
    }

    halt();
    return BT::NodeStatus::FAILURE;
}

void RecoveryNode::halt() {
    ControlNode::halt();
    m_retry_count = 0;
    m_current_child_idx = 0;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::RecoveryNode>("RecoveryNode"); }