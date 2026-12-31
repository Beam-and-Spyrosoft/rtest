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
// @file      client_default_readiness_test.cpp
// @date      2026-12-31
//
// @brief     Clients report their server as ready until a mock says otherwise (GitHub issue #144).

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

TEST(ClientDefaultReadiness, ActionClientWithoutMockIsReady)
{
  auto node = std::make_shared<rclcpp::Node>("client_default_readiness_node");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");

  EXPECT_TRUE(client->wait_for_action_server(std::chrono::seconds(1)));
  EXPECT_TRUE(client->action_server_is_ready());
}

TEST(ClientDefaultReadiness, ServiceClientWithoutMockIsReady)
{
  auto node = std::make_shared<rclcpp::Node>("client_default_readiness_node");
  auto client = node->create_client<SetBool>("set_bool");

  EXPECT_TRUE(client->wait_for_service(std::chrono::seconds(1)));
  EXPECT_TRUE(client->service_is_ready());
}

TEST(ClientDefaultReadiness, ActionClientFollowsItsMock)
{
  auto node = std::make_shared<rclcpp::Node>("client_default_readiness_node");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto mock = rtest::experimental::findActionClient<Fibonacci>(node, "fibonacci");
  ASSERT_TRUE(mock);

  EXPECT_CALL(*mock, action_server_is_ready()).WillOnce(::testing::Return(false));
  EXPECT_CALL(*mock, wait_for_action_server(::testing::_)).WillOnce(::testing::Return(false));

  EXPECT_FALSE(client->action_server_is_ready());
  EXPECT_FALSE(client->wait_for_action_server(std::chrono::seconds(1)));
}

TEST(ClientDefaultReadiness, ServiceClientFollowsItsMock)
{
  auto node = std::make_shared<rclcpp::Node>("client_default_readiness_node");
  auto client = node->create_client<SetBool>("set_bool");
  auto mock = rtest::findServiceClient<SetBool>(node, "set_bool");
  ASSERT_TRUE(mock);

  EXPECT_CALL(*mock, service_is_ready()).WillOnce(::testing::Return(false));
  EXPECT_CALL(*mock, wait_for_service(::testing::_)).WillOnce(::testing::Return(false));

  EXPECT_FALSE(client->service_is_ready());
  EXPECT_FALSE(client->wait_for_service(std::chrono::seconds(1)));
}
