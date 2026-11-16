#include "nav3d_behavior_tree/plugins/decorator/path_longer_on_approach.hpp"

#include "nav3d_util/geometry_utils.hpp"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

PathLongerOnApproach::PathLongerOnApproach(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
}

bool PathLongerOnApproach::isPathUpdated(nav_msgs::msg::Path& new_path, nav_msgs::msg::Path& old_path) {
    return old_path.poses.size() != 0 && new_path.poses.size() != 0 && new_path.poses.size() != old_path.poses.size() &&
           old_path.poses.back().pose.position == new_path.poses.back().pose.position;
}

bool PathLongerOnApproach::isRobotInGoalProximity(nav_msgs::msg::Path& old_path, double& prox_leng) {
    return nav3d_util::geometry_utils::calculate_path_length(old_path, 0) < prox_leng;
}

bool PathLongerOnApproach::isNewPathLonger(nav_msgs::msg::Path& new_path, nav_msgs::msg::Path& old_path,
                                           double& length_factor) {
    return nav3d_util::geometry_utils::calculate_path_length(new_path, 0) >
           length_factor * nav3d_util::geometry_utils::calculate_path_length(old_path, 0);
}

inline BT::NodeStatus PathLongerOnApproach::tick() {
    getInput("path", m_new_path);
    getInput("prox_len", m_prox_len);
    getInput("length_factor", m_length_factor);

    if (m_first_time == false) {
        if (m_old_path.poses.empty() || m_new_path.poses.empty() ||
            m_old_path.poses.back().pose != m_new_path.poses.back().pose) {
            m_first_time = true;
        }
    }
    setStatus(BT::NodeStatus::RUNNING);

    if (isPathUpdated(m_new_path, m_old_path) && isRobotInGoalProximity(m_old_path, m_prox_len) &&
        isNewPathLonger(m_new_path, m_old_path, m_length_factor) && !m_first_time) {
        const BT::NodeStatus child_state = child_node_->executeTick();
        switch (child_state) {
        case BT::NodeStatus::SKIPPED:
        case BT::NodeStatus::RUNNING:
            return child_state;
        case BT::NodeStatus::SUCCESS:
        case BT::NodeStatus::FAILURE:
            m_old_path = m_new_path;
            resetChild();
            return child_state;
        default:
            m_old_path = m_new_path;
            return BT::NodeStatus::FAILURE;
        }
    }
    m_old_path = m_new_path;
    m_first_time = false;
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) {
    factory.registerNodeType<nav3d_behavior_tree::PathLongerOnApproach>("PathLongerOnApproach");
}