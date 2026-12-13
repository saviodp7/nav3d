#pragma once

#include "behaviortree_cpp/condition_node.h"

#include <cstdint>
#include <memory>
#include <string>

namespace nav3d_util {
class VehicleStateMonitor;
}

namespace nav3d_behavior_tree {

class VehicleStateCondition : public BT::ConditionNode {
  public:
    enum class Operation { NAVIGATE, TAKEOFF };

    VehicleStateCondition(const std::string& name, const BT::NodeConfiguration& config, Operation operation);

    BT::NodeStatus tick() override;
    static BT::PortsList providedPorts();

  private:
    BT::NodeStatus fail(uint16_t error_code, const char* message);

    Operation m_operation;
    double m_state_timeout_s;
    std::shared_ptr<const nav3d_util::VehicleStateMonitor> m_state_monitor;
};

} // namespace nav3d_behavior_tree
