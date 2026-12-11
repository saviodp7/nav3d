#include "nav3d_behavior_tree/plugins/action/takeoff_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

TakeoffAction::TakeoffAction(const std::string& xml_tag_name, const std::string& action_name,
                             const BT::NodeConfiguration& conf)
    : BtActionNode<nav3d_msgs::action::Takeoff>(xml_tag_name, action_name, conf) {}

void TakeoffAction::on_tick() {
    const auto height = getInput("height_m", m_goal.height_m);
    if (!height) {
        m_should_send_goal = false;
        const std::string message = "Cannot read Takeoff height_m: " + height.error();
        RCLCPP_ERROR(m_node->get_logger(), "%s", message.c_str());
        setOutput("error_code_id", ActionResult::INVALID_HEIGHT);
        setOutput("error_msg", message);
    }
}

BT::NodeStatus TakeoffAction::on_success() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus TakeoffAction::on_aborted() {
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus TakeoffAction::on_cancelled() {
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "Takeoff cancelled");
    return BT::NodeStatus::FAILURE;
}

void TakeoffAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::TakeoffAction>(name, "takeoff", config);
    };

    factory.registerBuilder<nav3d_behavior_tree::TakeoffAction>("Takeoff", builder);
}
