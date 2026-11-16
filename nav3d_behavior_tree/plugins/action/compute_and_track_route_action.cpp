#include "nav3d_behavior_tree/plugins/action/compute_and_track_route_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

ComputeAndTrackRouteAction::ComputeAndTrackRouteAction(const std::string& xml_tag_name, const std::string& action_name,
                                                       const BT::NodeConfiguration& conf)
    : BtActionNode<Action>(xml_tag_name, action_name, conf) {}

void ComputeAndTrackRouteAction::on_tick() {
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

BT::NodeStatus ComputeAndTrackRouteAction::on_success() {
    setOutput("execution_duration", m_result.result->execution_duration);
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

BT::NodeStatus ComputeAndTrackRouteAction::on_aborted() {
    setOutput("execution_duration", builtin_interfaces::msg::Duration());
    setOutput("error_code_id", m_result.result->error_code);
    setOutput("error_msg", m_result.result->error_msg);
    return BT::NodeStatus::FAILURE;
}

BT::NodeStatus ComputeAndTrackRouteAction::on_cancelled() {
    setOutput("execution_duration", builtin_interfaces::msg::Duration());
    setOutput("error_code_id", ActionResult::NONE);
    setOutput("error_msg", "");
    return BT::NodeStatus::SUCCESS;
}

void ComputeAndTrackRouteAction::on_timeout() {
    setOutput("error_code_id", ActionResult::TIMEOUT);
    setOutput("error_msg", "Behavior Tree action client timed out waiting.");
}

void ComputeAndTrackRouteAction::on_wait_for_result(std::shared_ptr<const Action::Feedback> /*feedback*/) {
    bool use_poses = false, use_start = false;
    getInput("use_start", use_start);
    getInput("use_poses", use_poses);

    if (m_goal.use_poses != use_poses) {
        m_goal_updated = true;
    }

    if (use_poses) {
        geometry_msgs::msg::PoseStamped goal;
        getInput("goal", goal);
        if (m_goal.goal != goal) {
            m_goal_updated = true;
        }

        if (m_goal.use_start != use_start) {
            m_goal_updated = true;
        }
        if (use_start) {
            geometry_msgs::msg::PoseStamped start;
            getInput("start", start);
            if (m_goal.start != start) {
                m_goal_updated = true;
            }
        }
    } else {
        unsigned int start_id = 0;
        unsigned int goal_id = 0;
        getInput("start_id", start_id);
        getInput("goal_id", goal_id);
        if (m_goal.start_id != start_id) {
            m_goal_updated = true;
        }
        if (m_goal.goal_id != goal_id) {
            m_goal_updated = true;
        }
    }

    if (m_goal_updated) {
        on_tick();
    }
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) {
    BT::NodeBuilder builder = [](const std::string& name, const BT::NodeConfiguration& config) {
        return std::make_unique<nav3d_behavior_tree::ComputeAndTrackRouteAction>(name, "compute_and_track_route",
                                                                                 config);
    };

    factory.registerBuilder<nav3d_behavior_tree::ComputeAndTrackRouteAction>("ComputeAndTrackRoute", builder);
}