#pragma once

#include <chrono>

namespace nav3d_util {

/// Seconds elapsed from `from` to `to`. Negative if `to` precedes `from`.
template <typename Clock, typename Duration>
[[nodiscard]] double seconds_between(const std::chrono::time_point<Clock, Duration>& from,
                                     const std::chrono::time_point<Clock, Duration>& to) {
    return std::chrono::duration<double>(to - from).count();
}

} // namespace nav3d_util
