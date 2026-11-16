#pragma once

#include "rclcpp/rclcpp.hpp"

#include <memory>
#include <thread>

namespace nav3d_util {

class NodeThread {
  public:
    explicit NodeThread(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base);

    explicit NodeThread(rclcpp::executors::SingleThreadedExecutor::SharedPtr executor);

    template <typename NodeT> explicit NodeThread(const NodeT& node) : NodeThread(node->get_node_base_interface()) {}

    ~NodeThread();

  protected:
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr m_node;
    std::unique_ptr<std::thread> m_thread;
    rclcpp::Executor::SharedPtr m_executor;
};

} // namespace nav3d_util
