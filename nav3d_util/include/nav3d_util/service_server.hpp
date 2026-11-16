#pragma once

#include "rclcpp/rclcpp.hpp"

#include <functional>
#include <memory>
#include <string>

namespace nav3d_util {

template <class ServiceT, typename NodeT = rclcpp::Node::SharedPtr> class ServiceServer {
  public:
    using RequestType = typename ServiceT::Request;
    using ResponseType = typename ServiceT::Response;
    using CallbackType = std::function<void(const std::shared_ptr<rmw_request_id_t>, const std::shared_ptr<RequestType>,
                                            std::shared_ptr<ResponseType>)>;
    using SharedPtr = std::shared_ptr<ServiceServer<ServiceT, NodeT>>;

    explicit ServiceServer(const std::string& service_name, const NodeT& node, CallbackType callback,
                           const rclcpp::QoS& qos = rclcpp::ServicesQoS(),
                           rclcpp::CallbackGroup::SharedPtr callback_group = nullptr)
        : m_service_name(service_name), m_callback(std::move(callback)) {
        m_server = node->template create_service<ServiceT>(
            m_service_name,
            [this](const std::shared_ptr<rmw_request_id_t> request_header, const std::shared_ptr<RequestType> request,
                   std::shared_ptr<ResponseType> response) {
                m_callback(request_header, request, std::move(response));
            },
            qos, callback_group);
    }

    const std::string& getServiceName() const { return m_service_name; }

  protected:
    std::string m_service_name;
    CallbackType m_callback;
    typename rclcpp::Service<ServiceT>::SharedPtr m_server;
};

} // namespace nav3d_util
