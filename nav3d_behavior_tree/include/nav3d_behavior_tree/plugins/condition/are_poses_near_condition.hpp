#pragma once

#include "behaviortree_cpp/condition_node.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class ArePosesNearCondition : public BT::ConditionNode {
  public:
    ArePosesNearCondition(const std::string& condition_name, const BT::NodeConfiguration& conf);

    ~ArePosesNearCondition() override = default;

    BT::NodeStatus tick() override;

    void initialize();

    bool arePosesNearby();

    static BT::PortsList providedPorts() {
        return {BT::InputPort<geometry_msgs::msg::PoseStamped>("ref_pose", "Destination"),
                BT::InputPort<geometry_msgs::msg::PoseStamped>("target_pose", "Destination"),
                BT::InputPort<std::string>("global_frame", "Global frame"),
                BT::InputPort<double>("tolerance", 0.5, "Tolerance")};
    }

  private:
    rclcpp::Node::SharedPtr m_node;
    std::shared_ptr<tf2_ros::Buffer> m_tf;
    double m_transform_tolerance;
    std::string m_global_frame;
};

} // namespace nav3d_behavior_tree