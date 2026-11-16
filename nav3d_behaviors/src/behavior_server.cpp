#include "nav3d_behaviors/behavior_server.hpp"

#include "nav3d_util/node_utils.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2_ros/create_timer_ros.h"

#include <exception>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace {

rclcpp::NodeOptions withAutoDeclaredParams(const rclcpp::NodeOptions& in) {
    auto out = in;
    out.automatically_declare_parameters_from_overrides(true);
    return out;
}

} // namespace

namespace nav3d_behaviors {

BehaviorServer::BehaviorServer(const rclcpp::NodeOptions& options)
    : nav3d_util::LifecycleNode("behavior_server", "", withAutoDeclaredParams(options)),
      m_plugin_loader("nav3d_core", "nav3d_core::Behavior") {
    nav3d_util::declare_parameter_if_not_declared(this, "behavior_plugins",
                                                  rclcpp::ParameterValue(std::vector<std::string>{}));
}

nav3d_util::CallbackReturn BehaviorServer::on_configure(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Configuring behavior server");

    if (!m_behaviors.empty() || m_tf || m_tf_listener) {
        RCLCPP_ERROR(get_logger(), "Behavior server still holds resources from a previous configuration");
        return nav3d_util::CallbackReturn::ERROR;
    }

    try {
        const auto ids = get_parameter("behavior_plugins").as_string_array();
        if (ids.empty()) {
            RCLCPP_INFO(get_logger(), "No behavior plugins configured; server has no actions yet");
        }

        std::unordered_set<std::string> unique_ids;
        for (const auto& id : ids) {
            if (id.empty() || !unique_ids.insert(id).second) {
                throw std::runtime_error("behavior_plugins contains an empty or duplicate ID: '" + id + "'");
            }
        }

        m_tf = std::make_shared<tf2_ros::Buffer>(get_clock());
        auto timer_interface =
            std::make_shared<tf2_ros::CreateTimerROS>(get_node_base_interface(), get_node_timers_interface());
        m_tf->setCreateTimerInterface(timer_interface);
        m_tf->setUsingDedicatedThread(true);
        m_tf_listener = std::make_shared<tf2_ros::TransformListener>(*m_tf, this, false);

        for (const auto& id : ids) {
            std::string type;
            try {
                type = nav3d_util::get_plugin_type_param(this, id);
                RCLCPP_INFO(get_logger(), "Loading behavior '%s' of type '%s'", id.c_str(), type.c_str());

                m_behaviors.push_back(PluginEntry{id, type, m_plugin_loader.createUniqueInstance(type)});
                m_behaviors.back().plugin->configure(rclcpp_lifecycle::LifecycleNode::WeakPtr(shared_from_this()), id,
                                                     m_tf);
            } catch (const std::exception& ex) {
                throw std::runtime_error("plugin '" + id + "' (type '" + type + "'): " + ex.what());
            }
        }
    } catch (const std::exception& ex) {
        RCLCPP_ERROR(get_logger(), "Behavior server configuration failed: %s", ex.what());
        return cleanupPlugins() ? nav3d_util::CallbackReturn::FAILURE : nav3d_util::CallbackReturn::ERROR;
    }

    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BehaviorServer::on_activate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Activating behavior server");
    try {
        for (auto& behavior : m_behaviors) {
            behavior.active = true;
            try {
                behavior.plugin->activate();
            } catch (const std::exception& ex) {
                throw std::runtime_error("plugin '" + behavior.id + "' (type '" + behavior.type + "'): " + ex.what());
            }
        }
        createBond();
    } catch (const std::exception& ex) {
        RCLCPP_ERROR(get_logger(), "Behavior server activation failed: %s", ex.what());
        destroyBond();
        return deactivatePlugins() ? nav3d_util::CallbackReturn::FAILURE : nav3d_util::CallbackReturn::ERROR;
    }
    return nav3d_util::CallbackReturn::SUCCESS;
}

nav3d_util::CallbackReturn BehaviorServer::on_deactivate(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Deactivating behavior server");
    const bool clean = deactivatePlugins();
    destroyBond();
    return clean ? nav3d_util::CallbackReturn::SUCCESS : nav3d_util::CallbackReturn::ERROR;
}

nav3d_util::CallbackReturn BehaviorServer::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Cleaning up behavior server");
    return cleanupPlugins() ? nav3d_util::CallbackReturn::SUCCESS : nav3d_util::CallbackReturn::ERROR;
}

nav3d_util::CallbackReturn BehaviorServer::on_shutdown(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_INFO(get_logger(), "Shutting down behavior server");
    const bool deactivated = deactivatePlugins();
    destroyBond();
    const bool cleaned = cleanupPlugins();
    return deactivated && cleaned ? nav3d_util::CallbackReturn::SUCCESS : nav3d_util::CallbackReturn::ERROR;
}

nav3d_util::CallbackReturn BehaviorServer::on_error(const rclcpp_lifecycle::State& /*state*/) {
    RCLCPP_ERROR(get_logger(), "Behavior server entered lifecycle error state");
    const bool deactivated = deactivatePlugins();
    destroyBond();
    const bool cleaned = cleanupPlugins();
    return deactivated && cleaned ? nav3d_util::CallbackReturn::SUCCESS : nav3d_util::CallbackReturn::ERROR;
}

bool BehaviorServer::deactivatePlugins() noexcept {
    bool success = true;
    for (auto it = m_behaviors.rbegin(); it != m_behaviors.rend(); ++it) {
        if (!it->active) {
            continue;
        }
        try {
            it->plugin->deactivate();
            it->active = false;
        } catch (const std::exception& ex) {
            RCLCPP_ERROR(get_logger(), "Failed to deactivate behavior '%s': %s", it->id.c_str(), ex.what());
            success = false;
        } catch (...) {
            RCLCPP_ERROR(get_logger(), "Failed to deactivate behavior '%s': unknown error", it->id.c_str());
            success = false;
        }
    }
    return success;
}

bool BehaviorServer::cleanupPlugins() noexcept {
    bool success = true;
    for (auto it = m_behaviors.rbegin(); it != m_behaviors.rend(); ++it) {
        try {
            it->plugin->cleanup();
        } catch (const std::exception& ex) {
            RCLCPP_ERROR(get_logger(), "Failed to clean up behavior '%s': %s", it->id.c_str(), ex.what());
            success = false;
        } catch (...) {
            RCLCPP_ERROR(get_logger(), "Failed to clean up behavior '%s': unknown error", it->id.c_str());
            success = false;
        }
    }
    m_behaviors.clear();
    m_tf_listener.reset();
    m_tf.reset();
    return success;
}

} // namespace nav3d_behaviors

RCLCPP_COMPONENTS_REGISTER_NODE(nav3d_behaviors::BehaviorServer)
