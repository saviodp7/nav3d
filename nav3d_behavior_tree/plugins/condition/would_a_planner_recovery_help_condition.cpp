#include "nav3d_behavior_tree/plugins/condition/would_a_planner_recovery_help_condition.hpp"

#include <memory>

namespace nav3d_behavior_tree {

WouldAPlannerRecoveryHelp::WouldAPlannerRecoveryHelp(const std::string& condition_name,
                                                     const BT::NodeConfiguration& conf)
    : AreErrorCodesPresent(condition_name, conf) {
    m_error_codes_to_check = {ActionResult::UNKNOWN,        ActionResult::NO_VALID_PATH,
                              ActionResult::TIMEOUT,        ThroughActionResult::UNKNOWN,
                              ThroughActionResult::TIMEOUT, ThroughActionResult::NO_VALID_PATH};
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::WouldAPlannerRecoveryHelp>("WouldAPlannerRecoveryHelp");
}