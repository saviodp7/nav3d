#include "nav3d_behavior_tree/plugins/action/compute_path_through_poses_action.hpp"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

ComputePathThroughPosesAction::ComputePathThroughPosesAction(const std::string& xml_tag_name,
                                                             const std::string& action_name,
                                                             const BT::NodeConfiguration& conf)
    : BtActionNode<nav3d_msgs::action::ComputePathThroughPoses>(xml_tag_name, action_name, conf) {}

void ComputePathThroughPosesAction::on_tick() {
    getInput("goals", m_goal.goals);
    getInput("planner_id", m_goal.planner_id);
    m_goal.use_start = false;
    if (getInput("start", m_goal.start)) {
        m_goal.use_start = true;
    }
}

BT::NodeStatus ComputePathThroughPosesAction::on_success() {
    setOutput("path", m_result.result->path);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ComputePathThroughPosesAction::on_aborted() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus ComputePathThroughPosesAction::on_cancelled() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void ComputePathThroughPosesAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

void ComputePathThroughPosesAction::halt() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    BtActionNode::halt();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::ComputePathThroughPosesAction>(name, "compute_path_through_poses",
                                                                                    config);
    };

    factory.registerBuilder<nav3d_behavior_tree::ComputePathThroughPosesAction>("ComputePathThroughPoses", builder);
}