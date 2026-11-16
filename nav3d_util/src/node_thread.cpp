#include "nav3d_util/node_thread.hpp"

#include <memory>
#include <thread>

namespace nav3d_util {

NodeThread::NodeThread(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base) : m_node(std::move(node_base)) {
    m_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    m_thread = std::make_unique<std::thread>([this]() {
        m_executor->add_node(m_node);
        m_executor->spin();
        m_executor->remove_node(m_node);
    });
}

NodeThread::NodeThread(rclcpp::executors::SingleThreadedExecutor::SharedPtr executor)
    : m_executor(std::move(executor)) {
    m_thread = std::make_unique<std::thread>([this]() { m_executor->spin(); });
}

NodeThread::~NodeThread() {
    if (m_executor) {
        m_executor->cancel();
    }
    if (m_thread && m_thread->joinable()) {
        m_thread->join();
    }
}

} // namespace nav3d_util
