#pragma once

#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include <memory>
#include <string>

namespace tf2_ros {
class Buffer;
}

namespace nav3d_core {

class Behavior {
  public:
    using Ptr = std::shared_ptr<Behavior>;

    virtual ~Behavior() noexcept = default;

    virtual void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, const std::string& name,
                           std::shared_ptr<tf2_ros::Buffer> tf) = 0;

    virtual void cleanup() = 0;
    virtual void activate() = 0;
    virtual void deactivate() = 0;
};

} // namespace nav3d_core
