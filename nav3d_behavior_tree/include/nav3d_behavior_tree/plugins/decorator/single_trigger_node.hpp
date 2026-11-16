#pragma once

#include "behaviortree_cpp/decorator_node.h"

#include <chrono>
#include <string>

namespace nav3d_behavior_tree {

class SingleTrigger : public BT::DecoratorNode {
  public:
    SingleTrigger(const std::string& name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() { return {}; }

  private:
    BT::NodeStatus tick() override;

    bool m_first_time;
};

} // namespace nav3d_behavior_tree