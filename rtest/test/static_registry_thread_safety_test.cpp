// Copyright 2026 Spyrosoft Limited.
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
// @file      static_registry_thread_safety_test.cpp
// @date      2026-12-04
//
// @brief     Registers and looks up entities of several nodes from several threads
//            at the same time to check that StaticMocksRegistry is thread-safe
//            (GitHub issue #40).

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <example_interfaces/action/fibonacci.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <rtest/static_registry.hpp>

#include <atomic>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace
{
using Fibonacci = example_interfaces::action::Fibonacci;
using SetBool = std_srvs::srv::SetBool;
using String = std_msgs::msg::String;

constexpr std::size_t kNodeCount = 8;
constexpr std::size_t kEntitiesPerNode = 40;
constexpr std::size_t kReaderCount = 4;

rclcpp::NodeOptions test_node_options()
{
  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  options.start_parameter_event_publisher(false);
  options.start_parameter_services(false);
  options.enable_rosout(false);
  return options;
}

std::string entity_name(const std::string & prefix, std::size_t index)
{
  return prefix + "_" + std::to_string(index);
}

// Keeps every entity created by one writer thread alive until the checks are done.
struct NodeEntities
{
  std::vector<rclcpp::Publisher<String>::SharedPtr> publishers;
  std::vector<rclcpp::Subscription<String>::SharedPtr> subscriptions;
  std::vector<rclcpp::TimerBase::SharedPtr> timers;
  std::vector<rclcpp::Service<SetBool>::SharedPtr> services;
  std::vector<rclcpp::Client<SetBool>::SharedPtr> clients;
  std::vector<rclcpp_action::Client<Fibonacci>::SharedPtr> action_clients;
};

void create_entities(const std::shared_ptr<rclcpp::Node> & node, NodeEntities & entities)
{
  for (std::size_t i = 0; i < kEntitiesPerNode; ++i) {
    entities.publishers.push_back(node->create_publisher<String>(entity_name("topic", i), 10));
    entities.subscriptions.push_back(
      node->create_subscription<String>(entity_name("topic", i), 10, [](String::UniquePtr) {}));
    entities.timers.push_back(node->create_wall_timer(100ms, []() {}));
    entities.services.push_back(node->create_service<SetBool>(
      entity_name("service", i),
      [](const std::shared_ptr<SetBool::Request> &, std::shared_ptr<SetBool::Response> response) {
        response->success = true;
      }));
    entities.clients.push_back(node->create_client<SetBool>(entity_name("service", i)));
  }
}

// Action clients queue themselves for lazy registration from their constructor, before
// they are owned by a shared_ptr, so they are created up front. Their registration
// then happens on the reader threads (getActionClient), concurrently with the writers.
void create_action_clients(const std::shared_ptr<rclcpp::Node> & node, NodeEntities & entities)
{
  for (std::size_t i = 0; i < kEntitiesPerNode; ++i) {
    entities.action_clients.push_back(
      rclcpp_action::create_client<Fibonacci>(node, entity_name("action", i)));
  }
}

// Exercises every read path of the registry, including the lazy action initialization.
void look_up_entities(const rtest::StaticMocksRegistry::NodeId & node_id)
{
  auto & registry = rtest::StaticMocksRegistry::instance();
  (void)registry.getNodePublishers(node_id);
  (void)registry.getPublisher(node_id, "/topic_0");
  (void)registry.getNodeSubscriptions(node_id);
  (void)registry.getSubscription(node_id, "/topic_0");
  (void)registry.getTimers(node_id);
  (void)registry.getNodeServices(node_id);
  (void)registry.getService(node_id, "service_0");
  (void)registry.getNodeServiceClients(node_id);
  (void)registry.getServiceClient(node_id, "service_0");
  (void)registry.getActionClient(node_id, "action_0");
  (void)registry.getMock(nullptr);
}
}  // namespace

class StaticRegistryThreadSafety : public ::testing::Test
{
protected:
  void SetUp() override { rtest::StaticMocksRegistry::instance().reset(); }

  void TearDown() override { rtest::StaticMocksRegistry::instance().reset(); }
};

TEST_F(StaticRegistryThreadSafety, ConcurrentRegistrationAndLookupFromManyThreads)
{
  std::vector<std::shared_ptr<rclcpp::Node>> nodes;
  std::vector<rtest::StaticMocksRegistry::NodeId> node_ids;
  for (std::size_t n = 0; n < kNodeCount; ++n) {
    nodes.push_back(
      std::make_shared<rclcpp::Node>(entity_name("concurrent_node", n), test_node_options()));
    node_ids.emplace_back(nodes.back()->get_node_base_interface()->get_shared_rcl_node_handle());
  }
  std::vector<NodeEntities> entities(kNodeCount);
  for (std::size_t n = 0; n < kNodeCount; ++n) {
    create_action_clients(nodes[n], entities[n]);
  }

  std::atomic<bool> start{false};
  std::atomic<std::size_t> writers_running{kNodeCount};

  std::vector<std::thread> threads;
  for (std::size_t n = 0; n < kNodeCount; ++n) {
    threads.emplace_back([&, n]() {
      while (!start.load()) {
        std::this_thread::yield();
      }
      create_entities(nodes[n], entities[n]);
      --writers_running;
    });
  }
  for (std::size_t r = 0; r < kReaderCount; ++r) {
    threads.emplace_back([&]() {
      while (!start.load()) {
        std::this_thread::yield();
      }
      while (writers_running.load() > 0) {
        for (const auto & node_id : node_ids) {
          look_up_entities(node_id);
        }
      }
    });
  }
  start = true;
  for (auto & thread : threads) {
    thread.join();
  }

  auto & registry = rtest::StaticMocksRegistry::instance();
  for (std::size_t n = 0; n < kNodeCount; ++n) {
    const auto & node_id = node_ids[n];
    const auto & created = entities[n];
    EXPECT_EQ(registry.getNodePublishers(node_id).size(), kEntitiesPerNode);
    EXPECT_EQ(registry.getNodeSubscriptions(node_id).size(), kEntitiesPerNode);
    EXPECT_EQ(registry.getTimers(node_id).size(), kEntitiesPerNode);
    EXPECT_EQ(registry.getNodeServices(node_id).size(), kEntitiesPerNode);
    EXPECT_EQ(registry.getNodeServiceClients(node_id).size(), kEntitiesPerNode);
    for (std::size_t i = 0; i < kEntitiesPerNode; ++i) {
      const auto topic = "/" + entity_name("topic", i);
      const auto service = entity_name("service", i);
      EXPECT_EQ(registry.getPublisher(node_id, topic).lock(), created.publishers[i]);
      EXPECT_EQ(registry.getSubscription(node_id, topic).lock(), created.subscriptions[i]);
      EXPECT_EQ(registry.getService(node_id, service).lock(), created.services[i]);
      EXPECT_EQ(registry.getServiceClient(node_id, service).lock(), created.clients[i]);
      EXPECT_EQ(
        registry.getActionClient(node_id, entity_name("action", i)).lock(),
        created.action_clients[i]);
    }
  }
}

TEST_F(StaticRegistryThreadSafety, ConcurrentMockAttachAndDetach)
{
  constexpr std::size_t kThreadCount = 8;
  constexpr std::size_t kMocksPerThread = 200;
  auto & registry = rtest::StaticMocksRegistry::instance();

  std::vector<std::vector<std::shared_ptr<rtest::MockBase>>> mocks(kThreadCount);
  std::vector<std::vector<int>> keys(kThreadCount, std::vector<int>(kMocksPerThread));

  std::atomic<bool> start{false};
  std::vector<std::thread> threads;
  for (std::size_t t = 0; t < kThreadCount; ++t) {
    threads.emplace_back([&, t]() {
      while (!start.load()) {
        std::this_thread::yield();
      }
      for (std::size_t i = 0; i < kMocksPerThread; ++i) {
        auto mock = std::make_shared<rtest::MockBase>();
        registry.attachMock(&keys[t][i], mock);
        mocks[t].push_back(mock);
        // Detach every other mock again so that erase races with insert and find.
        if (i % 2 == 1) {
          registry.detachMock(&keys[t][i - 1]);
        }
        (void)registry.getMock(&keys[t][i]);
      }
    });
  }
  start = true;
  for (auto & thread : threads) {
    thread.join();
  }

  for (std::size_t t = 0; t < kThreadCount; ++t) {
    for (std::size_t i = 0; i < kMocksPerThread; ++i) {
      auto found = registry.getMock(&keys[t][i]).lock();
      if (i % 2 == 0) {
        EXPECT_FALSE(found);
      } else {
        EXPECT_EQ(found, mocks[t][i]);
      }
    }
  }
}
