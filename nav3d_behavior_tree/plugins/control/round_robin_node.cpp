#include "nav3d_behavior_tree/plugins/control/round_robin_node.hpp"

#include <string>

namespace nav3d_behavior_tree {

RoundRobinNode::RoundRobinNode(const std::string& name) : BT::ControlNode::ControlNode(name, {}) {}

RoundRobinNode::RoundRobinNode(const std::string& name, const BT::NodeConfiguration& config)
    : BT::ControlNode(name, config) {}

BT::NodeStatus RoundRobinNode::tick() {
    const auto num_children = children_nodes_.size();

    setStatus(BT::NodeStatus::RUNNING);
    unsigned num_skipped_children = 0;

    while (m_num_failed_children + num_skipped_children < num_children) {
        TreeNode* child_node = children_nodes_[m_current_child_idx];
        const BT::NodeStatus child_status = child_node->executeTick();

        if (child_status != BT::NodeStatus::RUNNING) {
            if (++m_current_child_idx == num_children) {
                m_current_child_idx = 0;
            }
        }

        switch (child_status) {
        case BT::NodeStatus::SUCCESS: {
            m_num_failed_children = 0;
            ControlNode::haltChildren();
            return BT::NodeStatus::SUCCESS;
        }

        case BT::NodeStatus::FAILURE: {
            m_num_failed_children++;
            break;
        }

        case BT::NodeStatus::SKIPPED: {
            num_skipped_children++;
            break;
        }
        case BT::NodeStatus::RUNNING:
            return BT::NodeStatus::RUNNING;

        default:
            throw BT::LogicError("Invalid status return from BT node");
        }
    }

    const bool all_skipped = (num_skipped_children == num_children);
    halt();
    return all_skipped ? BT::NodeStatus::SKIPPED : BT::NodeStatus::FAILURE;
}

void RoundRobinNode::halt() {
    ControlNode::halt();
    m_current_child_idx = 0;
    m_num_failed_children = 0;
}

} // namespace nav3d_behavior_tree

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::RoundRobinNode>("RoundRobin"); }