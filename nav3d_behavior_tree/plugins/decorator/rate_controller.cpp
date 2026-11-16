#include "nav3d_behavior_tree/plugins/decorator/rate_controller.hpp"

#include <chrono>
#include <string>

namespace nav3d_behavior_tree {

RateController::RateController(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf), m_first_time(false) {}

void RateController::initialize() {
    double hz = 1.0;
    getInput("hz", hz);
    m_period = 1.0 / hz;
}

BT::NodeStatus RateController::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    if (!BT::isStatusActive(status())) {
        m_start = std::chrono::high_resolution_clock::now();
        m_first_time = true;
    }

    setStatus(BT::NodeStatus::RUNNING);

    auto now = std::chrono::high_resolution_clock::now();
    auto elapsed = now - m_start;

    using float_seconds = std::chrono::duration<float>;
    auto seconds = std::chrono::duration_cast<float_seconds>(elapsed);

    if (m_first_time || (child_node_->status() == BT::NodeStatus::RUNNING) || seconds.count() >= m_period) {
        m_first_time = false;
        const BT::NodeStatus child_state = child_node_->executeTick();

        switch (child_state) {
        case BT::NodeStatus::SKIPPED:
        case BT::NodeStatus::RUNNING:
        case BT::NodeStatus::FAILURE:
            return child_state;

        case BT::NodeStatus::SUCCESS:
            m_start = std::chrono::high_resolution_clock::now();
            return BT::NodeStatus::SUCCESS;

        default:
            return BT::NodeStatus::FAILURE;
        }
    }

    return status();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::RateController>("RateController"); }