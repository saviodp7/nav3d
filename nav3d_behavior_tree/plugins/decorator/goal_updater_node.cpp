#include "nav3d_behavior_tree/plugins/decorator/goal_updater_node.hpp"

#include "behaviortree_cpp/decorator_node.h"
#include "rclcpp/rclcpp.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

using std::placeholders::_1;

GoalUpdater::GoalUpdater(const std::string& name, const BT::NodeConfiguration& conf)
    : BT::DecoratorNode(name, conf), m_goal_updater_topic("goal_update"), m_goals_updater_topic("goals_update") {
    initialize();
    m_callback_group_executor.spin_some();
}

void GoalUpdater::initialize() { createROSInterfaces(); }

void GoalUpdater::createROSInterfaces() {
    if (!m_node) {
        m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    }

    if (!m_callback_group) {
        m_callback_group = m_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
        m_callback_group_executor.add_callback_group(m_callback_group, m_node->get_node_base_interface());
    }

    std::string goal_updater_topic_new;
    std::string goals_updater_topic_new;
    m_node->get_parameter_or<std::string>("goal_updater_topic", goal_updater_topic_new, "goal_update");
    m_node->get_parameter_or<std::string>("goals_updater_topic", goals_updater_topic_new, "goals_update");

    if (goal_updater_topic_new != m_goal_updater_topic || !m_goal_sub) {
        m_goal_updater_topic = goal_updater_topic_new;
        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_goal_sub = m_node->create_subscription<geometry_msgs::msg::PoseStamped>(
            m_goal_updater_topic, rclcpp::SystemDefaultsQoS(), std::bind(&GoalUpdater::callback_updated_goal, this, _1),
            sub_option);
    }

    if (goals_updater_topic_new != m_goals_updater_topic || !m_goals_sub) {
        m_goals_updater_topic = goals_updater_topic_new;
        rclcpp::SubscriptionOptions sub_option;
        sub_option.callback_group = m_callback_group;
        m_goals_sub = m_node->create_subscription<nav_msgs::msg::Goals>(
            m_goals_updater_topic, rclcpp::SystemDefaultsQoS(),
            std::bind(&GoalUpdater::callback_updated_goals, this, _1), sub_option);
    }
}

inline BT::NodeStatus GoalUpdater::tick() {
    if (!BT::isStatusActive(status())) {
        initialize();
    }

    geometry_msgs::msg::PoseStamped goal;
    nav_msgs::msg::Goals goals;

    getInput("input_goal", goal);
    getInput("input_goals", goals);

    m_callback_group_executor.spin_all(std::chrono::milliseconds(49));

    if (m_last_goal_received_set) {
        if (m_last_goal_received.header.stamp == rclcpp::Time(0)) {
            RCLCPP_WARN(m_node->get_logger(), "The received goal has no timestamp. Ignoring.");
            setOutput("output_goal", goal);
        } else {
            auto last_goal_received_time = rclcpp::Time(m_last_goal_received.header.stamp);
            auto goal_time = rclcpp::Time(goal.header.stamp);
            if (last_goal_received_time >= goal_time) {
                setOutput("output_goal", m_last_goal_received);
            } else {
                RCLCPP_INFO(m_node->get_logger(),
                            "The timestamp of the received goal (%f) is older than the current goal (%f). Ignoring the "
                            "received goal.",
                            last_goal_received_time.seconds(), goal_time.seconds());
                setOutput("output_goal", goal);
            }
        }
    } else {
        setOutput("output_goal", goal);
    }

    if (m_last_goals_received_set) {
        if (m_last_goals_received.goals.empty()) {
            setOutput("output_goals", goals);
        } else if (m_last_goals_received.header.stamp == rclcpp::Time(0)) {
            RCLCPP_WARN(m_node->get_logger(), "The received goals array has no timestamp. Ignoring.");
            setOutput("output_goals", goals);
        } else {
            auto last_goals_received_time = rclcpp::Time(m_last_goals_received.header.stamp);
            auto goals_time = rclcpp::Time(goals.header.stamp);
            if (last_goals_received_time >= goals_time) {
                setOutput("output_goals", m_last_goals_received);
            } else {
                RCLCPP_INFO(m_node->get_logger(),
                            "The timestamp of the received goals (%f) is older than the current goals (%f). Ignoring "
                            "the received goals.",
                            last_goals_received_time.seconds(), goals_time.seconds());
                setOutput("output_goals", goals);
            }
        }
    } else {
        setOutput("output_goals", goals);
    }

    return child_node_->executeTick();
}

void GoalUpdater::callback_updated_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    m_last_goal_received = *msg;
    m_last_goal_received_set = true;
}

void GoalUpdater::callback_updated_goals(const nav_msgs::msg::Goals::SharedPtr msg) {
    m_last_goals_received = *msg;
    m_last_goals_received_set = true;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"

BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::GoalUpdater>("GoalUpdater"); }