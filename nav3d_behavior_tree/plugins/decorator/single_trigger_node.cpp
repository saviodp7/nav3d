#include "nav3d_behavior_tree/plugins/decorator/single_trigger_node.hpp"

#include <chrono>
#include <string>

namespace nav3d_behavior_tree {

SingleTrigger::SingleTrigger(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf), m_first_time(true) {}

BT::NodeStatus SingleTrigger::tick() {
    if (!BT::isStatusActive(status())) {
        m_first_time = true;
    }

    setStatus(BT::NodeStatus::RUNNING);

    if (m_first_time) {
        const BT::NodeStatus child_state = child_node_->executeTick();

        switch (child_state) {
        case BT::NodeStatus::SKIPPED:
        case BT::NodeStatus::RUNNING:
            return child_state;

        case BT::NodeStatus::FAILURE:
        case BT::NodeStatus::SUCCESS:
            m_first_time = false;
            return child_state;

        default:
            m_first_time = false;
            return BT::NodeStatus::FAILURE;
        }
    }

    return BT::NodeStatus::FAILURE;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::SingleTrigger>("SingleTrigger"); }