#pragma once

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/control_node.h"

#include <string>

namespace nav3d_behavior_tree {

class RoundRobinNode : public BT::ControlNode {
  public:
    explicit RoundRobinNode(const std::string& name);

    RoundRobinNode(const std::string& name, const BT::NodeConfiguration& config);

    BT::NodeStatus tick() override;

    void halt() override;

    static BT::PortsList providedPorts() { return {}; }

  private:
    unsigned int m_current_child_idx{0};
    unsigned int m_num_failed_children{0};
};

} // namespace nav3d_behavior_tree