#include "nav3d_behavior_tree/plugins/action/compute_route_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

ComputeRouteAction::ComputeRouteAction(const std::string& xml_tag_name, const std::string& action_name,
                                       const BT::NodeConfiguration& conf)
    : BtActionNode<Action>(xml_tag_name, action_name, conf) {}

void ComputeRouteAction::on_tick() {
    bool use_poses = false, use_start = false;
    getInput("use_poses", use_poses);
    if (use_poses) {
        m_goal.use_poses = true;
        getInput("goal", m_goal.goal);

        m_goal.use_start = false;
        getInput("use_start", use_start);
        if (use_start) {
            getInput("start", m_goal.start);
            m_goal.use_start = true;
        }
    } else {
        getInput("start_id", m_goal.start_id);
        getInput("goal_id", m_goal.goal_id);
        m_goal.use_start = false;
        m_goal.use_poses = false;
    }
}

BT::NodeStatus ComputeRouteAction::on_success() {
    setOutput("path", m_result.result->path);
    setOutput("route", m_result.result->route);
    setOutput("planning_time", m_result.result->planning_time);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void ComputeRouteAction::resetPorts() {
    nav_msgs::msg::Path empty_path;
    setOutput("path", empty_path);

    nav3d_msgs::msg::Route empty_route;
    setOutput("route", empty_route);

    setOutput("planning_time", builtin_interfaces::msg::Duration());
}

BT::NodeStatus ComputeRouteAction::on_aborted() {
    resetPorts();
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus ComputeRouteAction::on_cancelled() {
    resetPorts();
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void ComputeRouteAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

void ComputeRouteAction::halt() {
    resetPorts();
    BtActionNode::halt();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::ComputeRouteAction>(name, "compute_route", config);
    };

    factory.registerBuilder<nav3d_behavior_tree::ComputeRouteAction>("ComputeRoute", builder);
}