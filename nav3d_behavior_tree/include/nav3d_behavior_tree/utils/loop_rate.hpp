#pragma once

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

#include <memory>

namespace nav3d_behavior_tree {

class LoopRate {
  public:
    LoopRate(const rclcpp::Duration& period, BT::Tree* tree)
        : m_clock(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)), m_period(period), m_last_interval(m_clock->now()),
          m_tree(tree) {}

    bool sleep() {
        auto now = m_clock->now();
        auto next_interval = m_last_interval + m_period;

        if (now < m_last_interval) {
            next_interval = now + m_period;
        }

        m_last_interval += m_period;

        if (next_interval <= now) {
            if (now > next_interval + m_period) {
                m_last_interval = now + m_period;
            }
            return false;
        }

        auto time_to_sleep = next_interval - now;
        std::chrono::nanoseconds time_to_sleep_ns(time_to_sleep.nanoseconds());
        m_tree->sleep(time_to_sleep_ns);
        return true;
    }

    std::chrono::nanoseconds period() const { return std::chrono::nanoseconds(m_period.nanoseconds()); }

  private:
    rclcpp::Clock::SharedPtr m_clock;
    rclcpp::Duration m_period;
    rclcpp::Time m_last_interval;
    BT::Tree* m_tree;
};

} // namespace nav3d_behavior_tree