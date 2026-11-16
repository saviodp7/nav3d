#include "nav3d_behavior_tree/plugins/action/compute_path_to_pose_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

ComputePathToPoseAction::ComputePathToPoseAction(const std::string& xml_tag_name, const std::string& action_name,
                                                 const BT::NodeConfiguration& conf)
    : BtActionNode<Action>(xml_tag_name, action_name, conf) {}

void ComputePathToPoseAction::on_tick() {
    getInput("goal", m_goal.goal);
    getInput("planner_id", m_goal.planner_id);

    m_goal.use_start = false;
    if (getInput("use_start", m_goal.use_start)) {
        if (m_goal.use_start && !getInput("start", m_goal.start)) {
            m_goal.use_start = false;
            RCLCPP_ERROR(m_node->get_logger(),
                         "use_start is set to true but no start pose was provided, falling back to default "
                         "behavior, i.e. using the current robot pose");
        }
    } else {
        if (getInput("start", m_goal.start)) {
            m_goal.use_start = true;
        }
    }
}

BT::NodeStatus ComputePathToPoseAction::on_success() {
    setOutput("path", m_result.result->path);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ComputePathToPoseAction::on_aborted() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus ComputePathToPoseAction::on_cancelled() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void ComputePathToPoseAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

void ComputePathToPoseAction::halt() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);
    BtActionNode::halt();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::ComputePathToPoseAction>(name, "compute_path_to_pose", config);
    };

    factory.registerBuilder<nav3d_behavior_tree::ComputePathToPoseAction>("ComputePathToPose", builder);
}