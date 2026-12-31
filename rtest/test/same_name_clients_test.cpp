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
// @file      same_name_clients_test.cpp
// @date      2026-12-31
//
// @brief     Every client of a node can be mocked when several share a name (GitHub issue #143).

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <example_interfaces/action/fibonacci.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <rtest/action_client_mock.hpp>
#include <rtest/service_client_mock.hpp>

#include <chrono>
#include <memory>

namespace
{
using Fibonacci = example_interfaces::action::Fibonacci;
using SetBool = std_srvs::srv::SetBool;
}  // namespace

TEST(SameNameClients, FindActionClientsReturnsAMockForEveryClient)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto first = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto second = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");

  auto mocks = rtest::experimental::findActionClients<Fibonacci>(node, "fibonacci");
  ASSERT_EQ(mocks.size(), 2u);

  EXPECT_CALL(*mocks[0], action_server_is_ready()).WillOnce(::testing::Return(true));
  EXPECT_CALL(*mocks[1], action_server_is_ready()).WillOnce(::testing::Return(false));
  EXPECT_TRUE(first->action_server_is_ready());
  EXPECT_FALSE(second->action_server_is_ready());
}

TEST(SameNameClients, FindActionClientsReturnsTheMockThatIsAlreadyAttached)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto first = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto second = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto first_mock = rtest::experimental::findActionClient<Fibonacci>(node, "fibonacci");
  ASSERT_TRUE(first_mock);

  auto mocks = rtest::experimental::findActionClients<Fibonacci>(node, "fibonacci");
  ASSERT_EQ(mocks.size(), 2u);
  EXPECT_EQ(mocks[0], first_mock);
}

TEST(SameNameClients, FindActionClientsSkipsDestroyedClients)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto first = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto second = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  ASSERT_EQ(rtest::experimental::findActionClients<Fibonacci>(node, "fibonacci").size(), 2u);
  first.reset();

  auto mocks = rtest::experimental::findActionClients<Fibonacci>(node, "fibonacci");
  ASSERT_EQ(mocks.size(), 1u);
  EXPECT_CALL(*mocks[0], action_server_is_ready()).WillOnce(::testing::Return(true));
  EXPECT_TRUE(second->action_server_is_ready());
}

TEST(SameNameClients, FindActionClientsIsEmptyForAnUnknownName)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");

  EXPECT_TRUE(rtest::experimental::findActionClients<Fibonacci>(node, "other").empty());
}

TEST(SameNameClients, FindServiceClientsReturnsAMockForEveryClient)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto first = node->create_client<SetBool>("set_bool");
  auto second = node->create_client<SetBool>("/set_bool");

  auto mocks = rtest::findServiceClients<SetBool>(node, "set_bool");
  ASSERT_EQ(mocks.size(), 2u);

  EXPECT_CALL(*mocks[0], service_is_ready()).WillOnce(::testing::Return(true));
  EXPECT_CALL(*mocks[1], service_is_ready()).WillOnce(::testing::Return(false));
  EXPECT_TRUE(first->service_is_ready());
  EXPECT_FALSE(second->service_is_ready());
}

TEST(SameNameClients, FindServiceClientsReturnsTheMockThatIsAlreadyAttached)
{
  auto node = std::make_shared<rclcpp::Node>("same_name_clients_node");
  auto first = node->create_client<SetBool>("set_bool");
  auto second = node->create_client<SetBool>("set_bool");
  auto first_mock = rtest::findServiceClient<SetBool>(node, "set_bool");
  ASSERT_TRUE(first_mock);

  auto mocks = rtest::findServiceClients<SetBool>(node, "/set_bool");
  ASSERT_EQ(mocks.size(), 2u);
  EXPECT_EQ(mocks[0], first_mock);
}
