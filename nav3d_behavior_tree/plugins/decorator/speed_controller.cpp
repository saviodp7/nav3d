#include "nav3d_behavior_tree/plugins/decorator/speed_controller.hpp"

#include "nav3d_util/geometry_utils.hpp"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

SpeedController::SpeedController(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf), m_first_tick(false), m_period(1.0), m_min_rate(0.1), m_max_rate(1.0),
      m_min_speed(0.0), m_max_speed(0.5) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

    getInput("min_rate", m_min_rate);
    getInput("max_rate", m_max_rate);
    getInput("min_speed", m_min_speed);
    getInput("max_speed", m_max_speed);

    if (m_min_rate <= 0.0 || m_max_rate <= 0.0) {
        std::string err_msg = "SpeedController node cannot have rate <= 0.0";
        RCLCPP_FATAL(m_node->get_logger(), "%s", err_msg.c_str());
        throw BT::BehaviorTreeException(err_msg);
    }

    m_d_rate = m_max_rate - m_min_rate;
    m_d_speed = m_max_speed - m_min_speed;

    m_odom_smoother = config().blackboard->get<std::shared_ptr<nav3d_util::OdomSmoother>>("odom_smoother");
}

inline BT::NodeStatus SpeedController::tick() {
    if (!BT::isStatusActive(status())) {
        BT::getInputOrBlackboard("goals", m_goals);
        BT::getInputOrBlackboard("goal", m_goal);
        m_period = 1.0 / m_max_rate;
        m_start = m_node->now();
        m_first_tick = true;
    }

    nav_msgs::msg::Goals current_goals;
    BT::getInputOrBlackboard("goals", current_goals);
    geometry_msgs::msg::PoseStamped current_goal;
    BT::getInputOrBlackboard("goal", current_goal);

    if (m_goal != current_goal || m_goals != current_goals) {
        m_period = 1.0 / m_max_rate;
        m_start = m_node->now();
        m_first_tick = true;
        m_goal = current_goal;
        m_goals = current_goals;
    }

    setStatus(BT::NodeStatus::RUNNING);

    auto elapsed = m_node->now() - m_start;

    if (m_first_tick || (child_node_->status() == BT::NodeStatus::RUNNING) || elapsed.seconds() >= m_period) {
        m_first_tick = false;

        if (elapsed.seconds() >= m_period) {
            updatePeriod();
            m_start = m_node->now();
        }

        return child_node_->executeTick();
    }

    return status();
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::SpeedController>("SpeedController"); }