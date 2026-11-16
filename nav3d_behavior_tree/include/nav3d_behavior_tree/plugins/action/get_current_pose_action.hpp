#pragma once

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_util/geometry_utils.hpp"
#include "nav3d_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"

#include <memory>
#include <string>
#include <vector>

namespace nav3d_behavior_tree {

class GetCurrentPoseAction : public BT::ActionNodeBase {
  public:
    GetCurrentPoseAction(const std::string& xml_tag_name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        return {
            BT::InputPort<std::string>("global_frame", "Global reference frame"),
            BT::InputPort<std::string>("robot_base_frame", "robot base frame"),
            BT::OutputPort<geometry_msgs::msg::PoseStamped>("current_pose", "Current pose output"),
        };
    }

  private:
    void halt() override {}
    BT::NodeStatus tick() override;

    std::string m_global_frame;
    std::string m_robot_base_frame;
    std::shared_ptr<tf2_ros::Buffer> m_tf;
    double m_transform_tolerance;
};

} // namespace nav3d_behavior_tree