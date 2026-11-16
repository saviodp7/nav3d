#include "nav3d_behavior_tree/plugins/action/publish_path_action.hpp"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

PublishPath::PublishPath(const std::string& name, const BT::NodeConfiguration& conf) : BT::ActionNodeBase(name, conf) {
    m_node = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    getInput("topic_name", m_topic_name);
    getInput("queue_size", m_queue_size);
    ensurePublisher();
}

void PublishPath::ensurePublisher() {
    if (!m_node) {
        return;
    }
    if (!m_pub || m_pub->get_topic_name() != (std::string("/") + m_topic_name)) {
        rclcpp::QoS qos(std::max(1, m_queue_size));
        m_pub = m_node->create_publisher<nav_msgs::msg::Path>(m_topic_name, qos);
    }
}

BT::NodeStatus PublishPath::tick() {
    nav_msgs::msg::Path path;
    if (!getInput("path", path)) {
        return BT::NodeStatus::FAILURE;
    }

    std::string topic = m_topic_name;
    int qs = m_queue_size;

    getInput("topic_name", topic);
    getInput("queue_size", qs);

    if (topic != m_topic_name || qs != m_queue_size) {
        m_topic_name = std::move(topic);
        m_queue_size = qs;
        m_pub.reset();
        ensurePublisher();
    }

    if (!m_pub) {
        return BT::NodeStatus::FAILURE;
    }

    m_pub->publish(path);
    return BT::NodeStatus::SUCCESS;
}

} // namespace nav3d_behavior_tree

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory) { factory.registerNodeType<nav3d_behavior_tree::PublishPath>("PublishPath"); }