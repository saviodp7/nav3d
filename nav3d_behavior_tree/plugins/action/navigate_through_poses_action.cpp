#include "nav3d_behavior_tree/plugins/action/navigate_through_poses_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

NavigateThroughPosesAction::NavigateThroughPosesAction(const std::string& xml_tag_name, const std::string& action_name,
                                                       const BT::NodeConfiguration& conf)
    : BtActionNode<nav3d_msgs::action::NavigateThroughPoses>(xml_tag_name, action_name, conf) {}

void NavigateThroughPosesAction::on_tick() {
    if (!getInput("goals", m_goal.poses)) {
        RCLCPP_ERROR(m_node->get_logger(), "NavigateThroughPosesAction: goal not provided");
        return;
    }
    getInput("behavior_tree", m_goal.behavior_tree);
}

BT::NodeStatus NavigateThroughPosesAction::on_success() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus NavigateThroughPosesAction::on_aborted() {
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus NavigateThroughPosesAction::on_cancelled() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void NavigateThroughPosesAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::NavigateThroughPosesAction>(name, "navigate_through_poses",
                                                                                 config);
    };

    factory.registerBuilder<nav3d_behavior_tree::NavigateThroughPosesAction>("NavigateThroughPoses", builder);
}