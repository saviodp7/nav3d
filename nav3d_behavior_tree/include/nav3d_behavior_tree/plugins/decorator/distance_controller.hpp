#pragma once

#include "behaviortree_cpp/decorator_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "tf2_ros/buffer.h"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class DistanceController : public BT::DecoratorNode {
  public:
    DistanceController(const std::string& name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("distance", 1.0, "Distance"),
                BT::InputPort<std::string>("global_frame", "Global frame"),
                BT::InputPort<std::string>("robot_base_frame", "Robot base frame")};
    }

  private:
    BT::NodeStatus tick() override;

    rclcpp::Node::SharedPtr m_node;

    std::shared_ptr<tf2_ros::Buffer> m_tf;
    double m_transform_tolerance;

    geometry_msgs::msg::PoseStamped m_start_pose;
    double m_distance;
    std::string m_global_frame;
    std::string m_robot_base_frame;

    bool m_first_time;
};

} // namespace nav3d_behavior_tree