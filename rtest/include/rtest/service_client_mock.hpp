// Copyright 2025 Spyrosoft Limited.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// @file      service_client_mock.hpp
// @author    Mariusz Szczepanik (mua@spyro-soft.com)
// @date      2025-05-28

#pragma once

#include <gmock/gmock.h>
#include <rtest/static_registry.hpp>
#include <rtest/client_base.hpp>

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <future>
#include <type_traits>
#include <vector>

#include "rcl/error_handling.h"
#include "rcl/client.h"
#include "rmw/error_handling.h"
#include "rmw/rmw.h"

#include "rclcpp/client.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_graph_interface.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/function_traits.hpp"

namespace rtest
{

template <typename ServiceT>
class ServiceClientMock : public MockBase
{
public:
  using Types = rclcpp::ClientTypes<ServiceT>;
  using FutureAndRequestId = typename Types::FutureResponseAndId;
  using SharedFutureAndRequestId = typename Types::SharedFutureAndRequestId;
  using SharedFutureWithRequestAndRequestId = typename Types::SharedFutureWithRequestAndRequestId;

  ServiceClientMock(rclcpp::ClientBase * client) : client_(client) {}
  ~ServiceClientMock() { StaticMocksRegistry::instance().detachMock(client_); }

  RCLCPP_SMART_PTR_ALIASES_ONLY(ServiceClientMock<ServiceT>)

  MOCK_METHOD(FutureAndRequestId, async_send_request, (typename Types::SharedRequest), ());
  MOCK_METHOD(
    SharedFutureAndRequestId,
    async_send_request_with_callback,
    (typename Types::SharedRequest, typename Types::CallbackType),
    ());
  MOCK_METHOD(
    SharedFutureWithRequestAndRequestId,
    async_send_request_with_callback_and_request,
    (typename Types::SharedRequest, typename Types::CallbackWithRequestType),
    ());
  MOCK_METHOD(bool, remove_pending_request, (int64_t), ());
  MOCK_METHOD(size_t, prune_pending_requests, (), ());
  MOCK_METHOD(
    size_t,
    prune_requests_older_than,
    ((std::chrono::time_point<std::chrono::system_clock>), (std::vector<int64_t> *)),
    ());
  MOCK_METHOD(bool, service_is_ready, (), ());
  MOCK_METHOD(bool, wait_for_service, ((std::chrono::duration<int64_t, std::milli>)), ());

private:
  rclcpp::ClientBase * client_{nullptr};
};

}  // namespace rtest

namespace rclcpp
{

template <typename ServiceT>
class Client : public ClientBase, public std::enable_shared_from_this<Client<ServiceT>>
{
public:
  using Types = rclcpp::ClientTypes<ServiceT>;

  using Request = typename Types::Request;
  using Response = typename Types::Response;
  using SharedRequest = typename Types::SharedRequest;
  using SharedResponse = typename Types::SharedResponse;

  using Promise = std::promise<SharedResponse>;
  using PromiseWithRequest = std::promise<std::pair<SharedRequest, SharedResponse>>;
  using SharedPromise = std::shared_ptr<Promise>;
  using SharedPromiseWithRequest = std::shared_ptr<PromiseWithRequest>;

  using FutureAndRequestId = typename Types::FutureAndRequestId;
  using SharedFutureAndRequestId = typename Types::SharedFutureAndRequestId;
  using SharedFutureWithRequestAndRequestId = typename Types::SharedFutureWithRequestAndRequestId;

  using CallbackType = typename Types::CallbackType;
  using CallbackWithRequestType = typename Types::CallbackWithRequestType;

  TEST_TOOLS_SMART_PTR_DEFINITIONS(Client<ServiceT>)

  Client(
    rclcpp::node_interfaces::NodeBaseInterface * node_base,
    std::shared_ptr<rclcpp::node_interfaces::NodeGraphInterface> & node_graph,
    const std::string & service_name,
    rcl_client_options_t &)
  : ClientBase(node_base, node_graph), service_name_(service_name)
  {
    node_id_ = node_base->get_shared_rcl_node_handle();
  }

  ~Client() override = default;

  std::shared_ptr<void> create_response() override
  {
    return std::shared_ptr<void>(new typename ServiceT::Response());
  }

  std::shared_ptr<rmw_request_id_t> create_request_header() override
  {
    return std::shared_ptr<rmw_request_id_t>(new rmw_request_id_t);
  }

  void handle_response(
#if RTEST_ROS_VERSION >= RTEST_ROS_LYRICAL
    const std::shared_ptr<rmw_request_id_t> & request_header,
    const std::shared_ptr<void> & response) override
#else
    std::shared_ptr<rmw_request_id_t> request_header,
    std::shared_ptr<void> response) override
#endif
  {
    (void)request_header;
    (void)response;
    throw std::runtime_error("not implemented");
  }

  FutureAndRequestId async_send_request(SharedRequest request)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)->async_send_request(
        request);
    }
    throw std::runtime_error("No mock attached");
  }

  SharedFutureAndRequestId async_send_request(SharedRequest request, CallbackType cb)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)
        ->async_send_request_with_callback(request, cb);
    }
    throw std::runtime_error("No mock attached");
  }

  SharedFutureWithRequestAndRequestId async_send_request(
    SharedRequest request,
    CallbackWithRequestType cb)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)
        ->async_send_request_with_callback_and_request(request, cb);
    }
    throw std::runtime_error("No mock attached");
  }

  /// All four overloads forward to ServiceClientMock::remove_pending_request(int64_t).
  /// Without an expectation or an attached mock they are no-ops returning false.
  bool remove_pending_request(int64_t request_id)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)
        ->remove_pending_request(request_id);
    }
    return false;
  }

  bool remove_pending_request(const FutureAndRequestId & future)
  {
    return remove_pending_request(future.request_id);
  }

  bool remove_pending_request(const SharedFutureAndRequestId & future)
  {
    return remove_pending_request(future.request_id);
  }

  bool remove_pending_request(const SharedFutureWithRequestAndRequestId & future)
  {
    return remove_pending_request(future.request_id);
  }

  size_t prune_pending_requests()
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)
        ->prune_pending_requests();
    }
    return 0;
  }

  /// Forwards to ServiceClientMock::prune_requests_older_than(). A vector with a custom allocator
  /// is not passed to the mock directly: the ids the mock reports are appended to it afterwards.
  template <typename AllocatorT = std::allocator<int64_t>>
  size_t prune_requests_older_than(
    std::chrono::time_point<std::chrono::system_clock> time_point,
    std::vector<int64_t, AllocatorT> * pruned_requests = nullptr)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (!mock) {
      return 0;
    }
    auto client_mock = std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock);
    if constexpr (std::is_same_v<AllocatorT, std::allocator<int64_t>>) {
      return client_mock->prune_requests_older_than(time_point, pruned_requests);
    } else {
      if (!pruned_requests) {
        return client_mock->prune_requests_older_than(time_point, nullptr);
      }
      std::vector<int64_t> pruned;
      auto count = client_mock->prune_requests_older_than(time_point, &pruned);
      pruned_requests->insert(pruned_requests->end(), pruned.begin(), pruned.end());
      return count;
    }
  }

  bool service_is_ready()
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)->service_is_ready();
    }
    return false;
  }

  bool wait_for_service(std::chrono::duration<int64_t, std::milli> timeout)
  {
    auto mock = rtest::StaticMocksRegistry::instance().getMock(this).lock();
    if (mock) {
      return std::static_pointer_cast<rtest::ServiceClientMock<ServiceT>>(mock)->wait_for_service(
        timeout);
    }
    return false;
  }

  void post_init_setup()
  {
    rtest::StaticMocksRegistry::instance().registerServiceClient<ServiceT>(
      node_id_, service_name_, this->weak_from_this());
  }

private:
  RCLCPP_DISABLE_COPY(Client)

  rtest::StaticMocksRegistry::NodeId node_id_;
  std::string service_name_;
};

}  // namespace rclcpp

namespace rtest
{

template <typename ServiceT, typename NodeT>
std::shared_ptr<ServiceClientMock<ServiceT>> findServiceClient(
  const std::shared_ptr<NodeT> & node,
  std::string serviceName)
{
  if (!serviceName.empty() && serviceName.front() == '/') {
    serviceName.erase(0, 1);
  }
  std::shared_ptr<ServiceClientMock<ServiceT>> client_mock{};
  auto client_base =
    StaticMocksRegistry::instance()
      .getServiceClient(node->get_node_base_interface()->get_shared_rcl_node_handle(), serviceName)
      .lock();

  if (client_base) {
    if (StaticMocksRegistry::instance().getMock(client_base.get()).lock()) {
      std::cerr << "rtest::findServiceClient() WARNING: ServiceClientMock already "
                   "attached to the Client\n";
    } else {
      client_mock = std::make_shared<ServiceClientMock<ServiceT>>(client_base.get());
      StaticMocksRegistry::instance().attachMock(client_base.get(), client_mock);
    }
  }
  return client_mock;
}

/**
 * @brief Find the mocks of all clients that the Node created for a service, in order of creation.
 * A client that has no mock yet gets one.
 */
template <typename ServiceT, typename NodeT>
std::vector<std::shared_ptr<ServiceClientMock<ServiceT>>> findServiceClients(
  const std::shared_ptr<NodeT> & node,
  std::string serviceName)
{
  if (!serviceName.empty() && serviceName.front() == '/') {
    serviceName.erase(0, 1);
  }
  std::vector<std::shared_ptr<ServiceClientMock<ServiceT>>> client_mocks{};
  for (const auto & client_base : StaticMocksRegistry::instance().getServiceClients(
         node->get_node_base_interface()->get_shared_rcl_node_handle(), serviceName)) {
    auto mock = StaticMocksRegistry::instance().getMock(client_base.get()).lock();
    if (mock) {
      client_mocks.push_back(std::static_pointer_cast<ServiceClientMock<ServiceT>>(mock));
    } else {
      client_mocks.push_back(std::make_shared<ServiceClientMock<ServiceT>>(client_base.get()));
      StaticMocksRegistry::instance().attachMock(client_base.get(), client_mocks.back());
    }
  }
  return client_mocks;
}

}  // namespace rtest