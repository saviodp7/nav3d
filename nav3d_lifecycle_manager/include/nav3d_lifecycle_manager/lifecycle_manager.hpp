#pragma once

#include "bondcpp/bond.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "nav3d_msgs/srv/manage_lifecycle_nodes.hpp"
#include "nav3d_util/lifecycle_service_client.hpp"
#include "nav3d_util/node_thread.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace nav3d_lifecycle_manager {

using namespace std::chrono_literals; // NOLINT
using nav3d_msgs::srv::ManageLifecycleNodes;

class LifecycleManager : public rclcpp::Node {
  public:
    explicit LifecycleManager(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~LifecycleManager();

  protected:
    rclcpp::CallbackGroup::SharedPtr m_callback_group;
    std::unique_ptr<nav3d_util::NodeThread> m_service_thread;

    rclcpp::Service<ManageLifecycleNodes>::SharedPtr m_manager_srv;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_is_active_srv;

    void managerCallback(const std::shared_ptr<rmw_request_id_t> request_header,
                         const std::shared_ptr<ManageLifecycleNodes::Request> request,
                         std::shared_ptr<ManageLifecycleNodes::Response> response);

    void isActiveCallback(const std::shared_ptr<rmw_request_id_t> request_header,
                          const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    bool startup();
    bool shutdown();
    bool reset(bool hard_reset = false);
    bool pause();
    bool resume();

    void onRclPreshutdown();
    void createLifecycleServiceClients();
    void shutdownAllNodes();
    void destroyLifecycleServiceClients();

    void createBondTimer();
    bool createBondConnection(const std::string& node_name);
    void destroyBondTimer();
    void checkBondConnections();
    void checkBondRespawnConnection();

    bool changeStateForNode(const std::string& node_name, std::uint8_t transition);

    bool changeStateForAllNodes(std::uint8_t transition, bool hard_change = false);

    void message(const std::string& msg);

    void CreateActiveDiagnostic(diagnostic_updater::DiagnosticStatusWrapper& stat);

    void registerRclPreshutdownCallback();

    rclcpp::TimerBase::SharedPtr m_init_timer;
    rclcpp::TimerBase::SharedPtr m_bond_timer;
    rclcpp::TimerBase::SharedPtr m_bond_respawn_timer;
    std::chrono::milliseconds m_bond_timeout;

    std::map<std::string, std::shared_ptr<bond::Bond>> m_bond_map;
    std::map<std::string, std::shared_ptr<nav3d_util::LifecycleServiceClient>> m_node_map;

    std::map<std::uint8_t, std::string> m_transition_label_map;
    std::unordered_map<std::uint8_t, std::uint8_t> m_transition_state_map;

    std::vector<std::string> m_node_names;

    bool m_autostart;
    bool m_attempt_respawn_reconnection;

    bool m_system_active{false};
    diagnostic_updater::Updater m_diagnostics_updater;

    rclcpp::Time m_bond_respawn_start_time{0};
    rclcpp::Duration m_bond_respawn_max_duration{10s};
};

} // namespace nav3d_lifecycle_manager