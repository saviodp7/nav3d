#pragma once

#include "nav3d_util/time_utils.hpp"

#include <chrono>

namespace nav3d_util {
class ExecutionTimer {
  public:
    using Clock = std::chrono::high_resolution_clock;
    using nanoseconds = std::chrono::nanoseconds;

    void start() noexcept { m_start = Clock::now(); }
    void end() noexcept { m_end = Clock::now(); }

    [[nodiscard]] nanoseconds elapsed_time() const noexcept { return m_end - m_start; }

    [[nodiscard]] double elapsed_time_in_seconds() const noexcept { return seconds_between(m_start, m_end); }

  private:
    Clock::time_point m_start{};
    Clock::time_point m_end{};
};
} // namespace nav3d_util
