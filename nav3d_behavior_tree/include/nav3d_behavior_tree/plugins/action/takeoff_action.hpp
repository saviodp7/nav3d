#pragma once

#include "nav3d_behavior_tree/bt_action_node.hpp"
#include "nav3d_msgs/action/takeoff.hpp"

#include <string>

namespace nav3d_behavior_tree {

class TakeoffAction : public BtActionNode<nav3d_msgs::action::Takeoff> {
    using Action = nav3d_msgs::action::Takeoff;
    using ActionResult = Action::Result;

  public:
    TakeoffAction(const std::string& xml_tag_name, const std::string& action_name, const BT::NodeConfiguration& conf);

    void on_tick() override;
    BT::NodeStatus on_success() override;
    BT::NodeStatus on_aborted() override;
    BT::NodeStatus on_cancelled() override;
    void on_timeout() override;

    static BT::PortsList providedPorts() {
        return providedBasicPorts({
            BT::InputPort<double>("height_m", 0.50, "Height to climb above the initial odometry position, in meters"),
            BT::OutputPort<ActionResult::_error_code_type>("error_code_id", "Takeoff error code"),
            BT::OutputPort<std::string>("error_msg", "Takeoff error message"),
        });
    }
};

} // namespace nav3d_behavior_tree
