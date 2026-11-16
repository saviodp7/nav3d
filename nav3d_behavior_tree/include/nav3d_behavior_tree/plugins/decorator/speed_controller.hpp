#pragma once

#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/json_export.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "nav3d_util/odometry_utils.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

class SpeedController : public BT::DecoratorNode {
  public:
    SpeedController(const std::string& name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        BT::RegisterJsonDefinition<geometry_msgs::msg::PoseStamped>();
        BT::RegisterJsonDefinition<nav_msgs::msg::Goals>();

        return {
            BT::InputPort<double>("min_rate", 0.1, "Minimum rate"),
            BT::InputPort<double>("max_rate", 1.0, "Maximum rate"),
            BT::InputPort<double>("min_speed", 0.0, "Minimum speed"),
            BT::InputPort<double>("max_speed", 0.5, "Maximum speed"),
            BT::InputPort<nav_msgs::msg::Goals>("goals", "Vector of navigation goals"),
            BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Navigation goal"),
        };
    }

  private:
    BT::NodeStatus tick() override;

    inline double getScaledRate(const double& speed) {
        return std::max(std::min((((speed - m_min_speed) / m_d_speed) * m_d_rate) + m_min_rate, m_max_rate),
                        m_min_rate);
    }

    inline void updatePeriod() {
        auto velocity = m_odom_smoother->getTwist();
        double speed = std::hypot(velocity.linear.x, velocity.linear.y);
        double rate = getScaledRate(speed);
        m_period = 1.0 / rate;
    }

    rclcpp::Node::SharedPtr m_node;

    rclcpp::Time m_start;

    std::shared_ptr<nav3d_util::OdomSmoother> m_odom_smoother;

    bool m_first_tick;

    double m_period;

    double m_min_rate;
    double m_max_rate;
    double m_d_rate;

    double m_min_speed;
    double m_max_speed;
    double m_d_speed;

    geometry_msgs::msg::PoseStamped m_goal;
    nav_msgs::msg::Goals m_goals;
};

} // namespace nav3d_behavior_tree