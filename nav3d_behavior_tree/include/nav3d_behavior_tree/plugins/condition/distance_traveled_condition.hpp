#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class DistanceTraveledCondition : public BT::ConditionNode {
  public:
    DistanceTraveledCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    DistanceTraveledCondition() = delete;

    BT::NodeStatus tick() override;

    void initialize();

    static BT::PortsList providedPorts() {
        return {BT::InputPort<double>("distance", 1.0, "Distance"),
                BT::InputPort<std::string>("global_frame", "Global frame"),
                BT::InputPort<std::string>("robot_base_frame", "Robot base frame")};
    }

  private:
    rclcpp::Node::SharedPtr m_node;
    std::shared_ptr<tf2_ros::Buffer> m_tf;

    geometry_msgs::msg::PoseStamped m_start_pose;

    double m_distance;
    double m_transform_tolerance;
    std::string m_global_frame;
    std::string m_robot_base_frame;
};

} // namespace nav3d_behavior_tree