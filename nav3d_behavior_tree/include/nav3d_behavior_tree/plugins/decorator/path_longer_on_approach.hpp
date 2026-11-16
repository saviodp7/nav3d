#pragma once

#include "behaviortree_cpp/decorator_node.h"
#include "behaviortree_cpp/json_export.h"
#include "nav3d_behavior_tree/bt_utils.hpp"
#include "nav3d_behavior_tree/json_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

#include <limits>
#include <memory>
#include <string>

namespace nav3d_behavior_tree {

class PathLongerOnApproach : public BT::DecoratorNode {
  public:
    PathLongerOnApproach(const std::string& name, const BT::NodeConfiguration& conf);

    static BT::PortsList providedPorts() {
        BT::RegisterJsonDefinition<nav_msgs::msg::Path>();

        return {
            BT::InputPort<nav_msgs::msg::Path>("path", "Planned Path"),
            BT::InputPort<double>("prox_len", 3.0, "Proximity length (m) for the path to be longer on approach"),
            BT::InputPort<double>("length_factor", 2.0,
                                  "Length multiplication factor to check if the path is significantly longer"),
        };
    }

    BT::NodeStatus tick() override;

  private:
    bool isPathUpdated(nav_msgs::msg::Path& new_path, nav_msgs::msg::Path& old_path);

    bool isRobotInGoalProximity(nav_msgs::msg::Path& old_path, double& prox_leng);

    bool isNewPathLonger(nav_msgs::msg::Path& new_path, nav_msgs::msg::Path& old_path, double& length_factor);

  private:
    nav_msgs::msg::Path m_new_path;
    nav_msgs::msg::Path m_old_path;
    double m_prox_len = std::numeric_limits<double>::max();
    double m_length_factor = std::numeric_limits<double>::max();
    rclcpp::Node::SharedPtr m_node;
    bool m_first_time = true;
};

} // namespace nav3d_behavior_tree