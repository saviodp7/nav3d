#pragma once

#include "behaviortree_cpp/control_node.h"

#include <string>

namespace nav3d_behavior_tree {

class RecoveryNode : public BT::ControlNode {
  public:
    RecoveryNode(const std::string& name, const BT::NodeConfiguration& conf);

    ~RecoveryNode() override = default;

    static BT::PortsList providedPorts() { return {BT::InputPort<int>("number_of_retries", 1, "Number of retries")}; }

  private:
    unsigned int m_current_child_idx;
    unsigned int m_number_of_retries;
    unsigned int m_retry_count;

    BT::NodeStatus tick() override;
    void halt() override;
};

} // namespace nav3d_behavior_tree