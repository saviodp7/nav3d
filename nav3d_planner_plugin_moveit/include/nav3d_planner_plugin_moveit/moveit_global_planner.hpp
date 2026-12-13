#pragma once

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_core/global_planner.hpp"
#include "nav3d_core/path_validity_checker.hpp"
#include "nav3d_planner_plugin_moveit/movegroup_interface.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace nav3d_planner_plugin_moveit {

class MoveItGlobalPlanner final : public nav3d_core::GlobalPlanner, public nav3d_core::PathValidityChecker {
  public:
    MoveItGlobalPlanner() = default;
    ~MoveItGlobalPlanner() override = default;

    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                   std::shared_ptr<tf2_ros::Buffer> tf) override;

    void cleanup() override;
    void activate() override;
    void deactivate() override;

    bool isPathValid(const nav_msgs::msg::Path& path, std::vector<int32_t>& invalid_pose_indices) override;

    nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                   const geometry_msgs::msg::PoseStamped& goal,
                                   std::function<bool()> cancel_checker) override;

  private:
    rclcpp_lifecycle::LifecycleNode::SharedPtr m_node;
    rclcpp::Logger m_logger{rclcpp::get_logger("nav3d_planner_plugin_moveit")};
    std::string m_name;
    std::shared_ptr<tf2_ros::Buffer> m_tf;

    std::unique_ptr<MoveGroupInterface> m_move_group_interface;

    std::string m_planning_group{"x500_group"};
    double m_planning_time_s{10.0};
    int m_planning_attempts{3};

    bool m_active{false};

    int m_validity_step{2};
    int m_validity_max_checks{200};
    int m_validity_timeout_ms{50};
    std::string m_state_validity_service_name{"check_state_validity"};

    std::string m_global_frame{"map"};
    double m_transform_tolerance_s{0.1};

    bool validatePose(const geometry_msgs::msg::PoseStamped& pose) const;

    nav_msgs::msg::Path toPath(const std::vector<geometry_msgs::msg::PoseStamped>& poses,
                               const std::string& frame_id) const;
};

} // namespace nav3d_planner_plugin_moveit