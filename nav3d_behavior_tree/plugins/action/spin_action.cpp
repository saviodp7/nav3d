#include "nav3d_behavior_tree/plugins/action/spin_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

SpinAction::SpinAction(const std::string& xml_tag_name, const std::string& action_name,
                       const BT::NodeConfiguration& conf)
    : BtActionNode<nav3d_msgs::action::Spin>(xml_tag_name, action_name, conf) {}

void SpinAction::initialize() {
    double dist = 0.0;
    getInput("spin_dist", dist);

    double time_allowance = 0.0;
    getInput("time_allowance", time_allowance);

    m_goal.target_yaw = dist;
    m_goal.time_allowance = rclcpp::Duration::from_seconds(time_allowance);

    getInput("is_recovery", m_is_recovery);
}

void SpinAction::on_tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    if (m_is_recovery) {
        increment_recovery_count();
    }
}

BT::NodeStatus SpinAction::on_success() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus SpinAction::on_aborted() {
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus SpinAction::on_cancelled() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void SpinAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::SpinAction>(name, "spin", config);
    };

    factory.registerBuilder<nav3d_behavior_tree::SpinAction>("Spin", builder);
}