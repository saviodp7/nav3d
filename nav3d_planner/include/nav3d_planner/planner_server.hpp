#pragma once

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav3d_core/global_planner.hpp"
#include "nav3d_core/path_validity_checker.hpp"
#include "nav3d_core/planner_exceptions.hpp"
#include "nav3d_msgs/action/compute_path_to_pose.hpp"
#include "nav3d_msgs/srv/is_path_valid.hpp"
#include "nav3d_util/lifecycle_node.hpp"
#include "nav3d_util/simple_action_server.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rmw/rmw.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace nav3d_planner {

class PlannerServer : public nav3d_util::LifecycleNode {
  public:
    explicit PlannerServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~PlannerServer() override = default;

  protected:
    nav3d_util::CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    nav3d_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

    using ActionToPose = nav3d_msgs::action::ComputePathToPose;
    using ActionToPoseResult = ActionToPose::Result;
    using ActionServerToPose = nav3d_util::SimpleActionServer<ActionToPose>;

    template <typename T> bool isServerInactive(std::unique_ptr<nav3d_util::SimpleActionServer<T>>& action_server);

    template <typename T> bool isCancelRequested(std::unique_ptr<nav3d_util::SimpleActionServer<T>>& action_server);

    template <typename T>
    void getPreemptedGoalIfRequested(std::unique_ptr<nav3d_util::SimpleActionServer<T>>& action_server,
                                     typename std::shared_ptr<const typename T::Goal>& goal);

    void computePlan();

    void publishPlan(const nav_msgs::msg::Path& path);

    void isPathValid(const std::shared_ptr<rmw_request_id_t> request_header,
                     const std::shared_ptr<nav3d_msgs::srv::IsPathValid::Request> request,
                     std::shared_ptr<nav3d_msgs::srv::IsPathValid::Response> response);

  private:
    pluginlib::ClassLoader<nav3d_core::GlobalPlanner> m_planner_loader;
    std::vector<std::string> m_planner_ids;
    std::unordered_map<std::string, nav3d_core::GlobalPlanner::Ptr> m_planners;

    std::unique_ptr<ActionServerToPose> m_action_server_pose;

    std::shared_ptr<tf2_ros::Buffer> m_tf;
    std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;

    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr m_plan_publisher;

    rclcpp::Service<nav3d_msgs::srv::IsPathValid>::SharedPtr m_is_path_valid_srv;

    std::string m_global_frame{"map"};
    std::string m_robot_base_frame{"base_link"};
    double m_transform_tolerance_s{0.1};

    double m_expected_planner_frequency_hz{1.0};
    std::string m_path_validity_planner_id{};
    double m_action_server_result_timeout_s{10.0};

    nav3d_core::GlobalPlanner::Ptr getPlannerOrThrow(const std::string& planner_id);
};

} // namespace nav3d_planner