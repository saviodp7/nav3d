#include "nav3d_lifecycle_manager/lifecycle_manager.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using namespace std::placeholders;

using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;
using nav3d_util::LifecycleServiceClient;

namespace nav3d_lifecycle_manager {

LifecycleManager::LifecycleManager(const rclcpp::NodeOptions& options)
    : Node("lifecycle_manager", options), m_diagnostics_updater(this) {
    RCLCPP_INFO(get_logger(), "Creating");

    declare_parameter("node_names", rclcpp::PARAMETER_STRING_ARRAY);
    declare_parameter("autostart", rclcpp::ParameterValue(false));
    declare_parameter("bond_timeout_s", 4.0);
    declare_parameter("bond_respawn_max_duration_s", 10.0);
    declare_parameter("attempt_respawn_reconnection", true);

    registerRclPreshutdownCallback();

    m_node_names = get_parameter("node_names").as_string_array();
    get_parameter("autostart", m_autostart);

    double bond_timeout_s;
    get_parameter("bond_timeout_s", bond_timeout_s);
    m_bond_timeout =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::duration<double>(bond_timeout_s));

    double respawn_timeout_s;
    get_parameter("bond_respawn_max_duration_s", respawn_timeout_s);
    m_bond_respawn_max_duration = rclcpp::Duration::from_seconds(respawn_timeout_s);

    get_parameter("attempt_respawn_reconnection", m_attempt_respawn_reconnection);

    m_callback_group = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);

    m_manager_srv = create_service<ManageLifecycleNodes>(
        get_name() + std::string("/manage_nodes"), std::bind(&LifecycleManager::managerCallback, this, _1, _2, _3),
        rclcpp::ServicesQoS(), m_callback_group);

    m_is_active_srv = create_service<std_srvs::srv::Trigger>(
        get_name() + std::string("/is_active"), std::bind(&LifecycleManager::isActiveCallback, this, _1, _2, _3),
        rclcpp::ServicesQoS(), m_callback_group);

    m_transition_state_map[Transition::TRANSITION_CONFIGURE] = State::PRIMARY_STATE_INACTIVE;
    m_transition_state_map[Transition::TRANSITION_CLEANUP] = State::PRIMARY_STATE_UNCONFIGURED;
    m_transition_state_map[Transition::TRANSITION_ACTIVATE] = State::PRIMARY_STATE_ACTIVE;
    m_transition_state_map[Transition::TRANSITION_DEACTIVATE] = State::PRIMARY_STATE_INACTIVE;
    m_transition_state_map[Transition::TRANSITION_UNCONFIGURED_SHUTDOWN] = State::PRIMARY_STATE_FINALIZED;

    m_transition_label_map[Transition::TRANSITION_CONFIGURE] = std::string("Configuring ");
    m_transition_label_map[Transition::TRANSITION_CLEANUP] = std::string("Cleaning up ");
    m_transition_label_map[Transition::TRANSITION_ACTIVATE] = std::string("Activating ");
    m_transition_label_map[Transition::TRANSITION_DEACTIVATE] = std::string("Deactivating ");
    m_transition_label_map[Transition::TRANSITION_UNCONFIGURED_SHUTDOWN] = std::string("Shutting down ");

    m_init_timer = this->create_wall_timer(0s, [this]() -> void {
        m_init_timer->cancel();
        createLifecycleServiceClients();
        if (m_autostart) {
            m_init_timer = this->create_wall_timer(
                0s,
                [this]() -> void {
                    m_init_timer->cancel();
                    startup();
                },
                m_callback_group);
        }
        auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        executor->add_callback_group(m_callback_group, get_node_base_interface());
        m_service_thread = std::make_unique<nav3d_util::NodeThread>(executor);
    });

    m_diagnostics_updater.setHardwareID("Nav3D");
    m_diagnostics_updater.add("Nav3D Health", this, &LifecycleManager::CreateActiveDiagnostic);
}

LifecycleManager::~LifecycleManager() {
    RCLCPP_INFO(get_logger(), "Destroying %s", get_name());
    m_service_thread.reset();
}

void LifecycleManager::managerCallback(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                                       const std::shared_ptr<ManageLifecycleNodes::Request> request,
                                       std::shared_ptr<ManageLifecycleNodes::Response> response) {
    switch (request->command) {
    case ManageLifecycleNodes::Request::STARTUP:
        response->success = startup();
        break;
    case ManageLifecycleNodes::Request::RESET:
        response->success = reset();
        break;
    case ManageLifecycleNodes::Request::SHUTDOWN:
        response->success = shutdown();
        break;
    case ManageLifecycleNodes::Request::PAUSE:
        response->success = pause();
        break;
    case ManageLifecycleNodes::Request::RESUME:
        response->success = resume();
        break;
    }
}

void LifecycleManager::isActiveCallback(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                                        const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                                        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    response->success = m_system_active;
}

void LifecycleManager::CreateActiveDiagnostic(diagnostic_updater::DiagnosticStatusWrapper& stat) {
    if (m_system_active) {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Nav3D is active");
    } else {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Nav3D is inactive");
    }
}

void LifecycleManager::createLifecycleServiceClients() {
    message("Creating and initializing lifecycle service clients");
    for (auto& node_name : m_node_names) {
        m_node_map[node_name] = std::make_shared<LifecycleServiceClient>(node_name, shared_from_this());
    }
}

void LifecycleManager::destroyLifecycleServiceClients() {
    message("Destroying lifecycle service clients");
    for (auto& kv : m_node_map) {
        kv.second.reset();
    }
}

bool LifecycleManager::createBondConnection(const std::string& node_name) {
    const double timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(m_bond_timeout).count();
    const double timeout_s = timeout_ns / 1e9;

    if (m_bond_map.find(node_name) == m_bond_map.end() && m_bond_timeout.count() > 0.0) {
        m_bond_map[node_name] = std::make_shared<bond::Bond>("bond", node_name, shared_from_this());
        m_bond_map[node_name]->setHeartbeatTimeout(timeout_s);
        m_bond_map[node_name]->setHeartbeatPeriod(0.10);
        m_bond_map[node_name]->start();
        if (!m_bond_map[node_name]->waitUntilFormed(
                rclcpp::Duration(rclcpp::Duration::from_nanoseconds(timeout_ns / 2)))) {
            RCLCPP_ERROR(get_logger(),
                         "Server %s was unable to be reached after %0.2fs by bond. "
                         "This server may be misconfigured.",
                         node_name.c_str(), timeout_s);
            return false;
        }
        RCLCPP_INFO(get_logger(), "Server %s connected with bond.", node_name.c_str());
    }

    return true;
}

bool LifecycleManager::changeStateForNode(const std::string& node_name, std::uint8_t transition) {
    message(m_transition_label_map[transition] + node_name);

    if (!m_node_map[node_name]->change_state(transition) ||
        !(m_node_map[node_name]->get_state() == m_transition_state_map[transition])) {
        RCLCPP_ERROR(get_logger(), "Failed to change state for node: %s", node_name.c_str());
        return false;
    }

    if (transition == Transition::TRANSITION_ACTIVATE) {
        return createBondConnection(node_name);
    } else if (transition == Transition::TRANSITION_DEACTIVATE) {
        m_bond_map.erase(node_name);
    }

    return true;
}

bool LifecycleManager::changeStateForAllNodes(std::uint8_t transition, bool hard_change) {
    if (transition == Transition::TRANSITION_CONFIGURE || transition == Transition::TRANSITION_ACTIVATE) {
        for (auto& node_name : m_node_names) {
            try {
                if (!changeStateForNode(node_name, transition) && !hard_change) {
                    return false;
                }
            } catch (const std::runtime_error& e) {
                RCLCPP_ERROR(get_logger(), "Failed to change state for node: %s. Exception: %s.", node_name.c_str(),
                             e.what());
                return false;
            }
        }
    } else {
        for (auto rit = m_node_names.rbegin(); rit != m_node_names.rend(); ++rit) {
            try {
                if (!changeStateForNode(*rit, transition) && !hard_change) {
                    return false;
                }
            } catch (const std::runtime_error& e) {
                RCLCPP_ERROR(get_logger(), "Failed to change state for node: %s. Exception: %s.", (*rit).c_str(),
                             e.what());
                return false;
            }
        }
    }
    return true;
}

void LifecycleManager::shutdownAllNodes() {
    message("Deactivate, cleanup, and shutdown nodes");
    changeStateForAllNodes(Transition::TRANSITION_DEACTIVATE);
    changeStateForAllNodes(Transition::TRANSITION_CLEANUP);
    changeStateForAllNodes(Transition::TRANSITION_UNCONFIGURED_SHUTDOWN);
}

bool LifecycleManager::startup() {
    message("Starting managed nodes bringup...");
    if (!changeStateForAllNodes(Transition::TRANSITION_CONFIGURE) ||
        !changeStateForAllNodes(Transition::TRANSITION_ACTIVATE)) {
        RCLCPP_ERROR(get_logger(), "Failed to bring up all requested nodes. Aborting bringup.");
        return false;
    }
    message("Managed nodes are active");
    m_system_active = true;
    createBondTimer();
    return true;
}

bool LifecycleManager::shutdown() {
    m_system_active = false;
    destroyBondTimer();

    message("Shutting down managed nodes...");
    shutdownAllNodes();
    destroyLifecycleServiceClients();
    message("Managed nodes have been shut down");
    return true;
}

bool LifecycleManager::reset(bool hard_reset) {
    m_system_active = false;
    destroyBondTimer();

    message("Resetting managed nodes...");
    if (!changeStateForAllNodes(Transition::TRANSITION_DEACTIVATE, hard_reset) ||
        !changeStateForAllNodes(Transition::TRANSITION_CLEANUP, hard_reset)) {
        if (!hard_reset) {
            RCLCPP_ERROR(get_logger(), "Failed to reset nodes: aborting reset");
            return false;
        }
    }

    message("Managed nodes have been reset");
    return true;
}

bool LifecycleManager::pause() {
    m_system_active = false;
    destroyBondTimer();

    message("Pausing managed nodes...");
    if (!changeStateForAllNodes(Transition::TRANSITION_DEACTIVATE)) {
        RCLCPP_ERROR(get_logger(), "Failed to pause nodes: aborting pause");
        return false;
    }

    message("Managed nodes have been paused");
    return true;
}

bool LifecycleManager::resume() {
    message("Resuming managed nodes...");
    if (!changeStateForAllNodes(Transition::TRANSITION_ACTIVATE)) {
        RCLCPP_ERROR(get_logger(), "Failed to resume nodes: aborting resume");
        return false;
    }

    message("Managed nodes are active");
    m_system_active = true;
    createBondTimer();
    return true;
}

void LifecycleManager::createBondTimer() {
    if (m_bond_timeout.count() <= 0) {
        return;
    }

    message("Creating bond timer...");
    m_bond_timer =
        this->create_wall_timer(200ms, std::bind(&LifecycleManager::checkBondConnections, this), m_callback_group);
}

void LifecycleManager::destroyBondTimer() {
    if (m_bond_timer) {
        message("Terminating bond timer...");
        m_bond_timer->cancel();
        m_bond_timer.reset();
    }
}

void LifecycleManager::onRclPreshutdown() {
    RCLCPP_INFO(get_logger(), "Running Nav3D LifecycleManager rcl preshutdown (%s)", this->get_name());

    destroyBondTimer();

    m_service_thread.reset();
    m_node_names.clear();
    m_node_map.clear();
    m_bond_map.clear();
}

void LifecycleManager::registerRclPreshutdownCallback() {
    rclcpp::Context::SharedPtr context = get_node_base_interface()->get_context();

    context->add_pre_shutdown_callback(std::bind(&LifecycleManager::onRclPreshutdown, this));
}

void LifecycleManager::checkBondConnections() {
    if (!m_system_active || !rclcpp::ok() || m_bond_map.empty()) {
        return;
    }

    for (auto& node_name : m_node_names) {
        if (!rclcpp::ok()) {
            return;
        }

        if (m_bond_map[node_name]->isBroken()) {
            message(std::string("Have not received a heartbeat from " + node_name + "."));

            RCLCPP_ERROR(get_logger(),
                         "CRITICAL FAILURE: SERVER %s IS DOWN after not receiving a heartbeat for %i ms."
                         " Shutting down related nodes.",
                         node_name.c_str(), static_cast<int>(m_bond_timeout.count()));

            reset(true);
            m_bond_map.clear();

            if (m_attempt_respawn_reconnection) {
                m_bond_respawn_timer = this->create_wall_timer(
                    1s, std::bind(&LifecycleManager::checkBondRespawnConnection, this), m_callback_group);
            }
            return;
        }
    }
}

void LifecycleManager::checkBondRespawnConnection() {
    if (m_bond_respawn_start_time.nanoseconds() == 0) {
        m_bond_respawn_start_time = now();
    }

    if (m_system_active || !rclcpp::ok() || m_node_names.empty()) {
        m_bond_respawn_start_time = rclcpp::Time(0);
        m_bond_respawn_timer.reset();
        return;
    }

    int live_servers = 0;
    const int max_live_servers = static_cast<int>(m_node_names.size());
    for (auto& node_name : m_node_names) {
        if (!rclcpp::ok()) {
            return;
        }

        try {
            m_node_map[node_name]->get_state();
            live_servers++;
        } catch (...) {
            break;
        }
    }

    if (live_servers == max_live_servers) {
        message("Successfully re-established connections from server respawns, starting back up.");
        m_bond_respawn_start_time = rclcpp::Time(0);
        m_bond_respawn_timer.reset();
        startup();
    } else if (now() - m_bond_respawn_start_time >= m_bond_respawn_max_duration) {
        message("Failed to re-establish connection from a server crash after maximum timeout.");
        m_bond_respawn_start_time = rclcpp::Time(0);
        m_bond_respawn_timer.reset();
    }
}

#define ANSI_COLOR_RESET "\x1b[0m"
#define ANSI_COLOR_BLUE "\x1b[34m"

void LifecycleManager::message(const std::string& msg) {
    RCLCPP_INFO(get_logger(), ANSI_COLOR_BLUE "\33[1m%s\33[0m" ANSI_COLOR_RESET, msg.c_str());
}

} // namespace nav3d_lifecycle_manager

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(nav3d_lifecycle_manager::LifecycleManager)
