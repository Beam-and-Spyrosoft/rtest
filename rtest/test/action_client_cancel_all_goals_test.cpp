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
// @file      action_client_cancel_all_goals_test.cpp
// @date      2026-12-31
//
// @brief     rclcpp_action::Client::async_cancel_all_goals() with and without a mock (GitHub issue #141).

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

TEST(ActionClientCancelAllGoals, ReturnsAnEmptyResponseWithoutMock)
{
  auto node = std::make_shared<rclcpp::Node>("cancel_all_goals_node");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");

  auto future = client->async_cancel_all_goals();

  ASSERT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
  ASSERT_TRUE(future.get());
  EXPECT_TRUE(future.get()->goals_canceling.empty());
}

TEST(ActionClientCancelAllGoals, ForwardsToTheMock)
{
  auto node = std::make_shared<rclcpp::Node>("cancel_all_goals_node");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  auto mock = rtest::experimental::findActionClient<Fibonacci>(node, "fibonacci");
  ASSERT_TRUE(mock);

  using CancelResponse = rtest::experimental::ActionClientMock<Fibonacci>::CancelResponse;
  auto response = std::make_shared<CancelResponse>();
  response->return_code = CancelResponse::ERROR_REJECTED;
  std::promise<CancelResponse::SharedPtr> promise;
  promise.set_value(response);
  EXPECT_CALL(*mock, async_cancel_all_goals(::testing::_))
    .WillOnce(::testing::Return(promise.get_future().share()));

  EXPECT_EQ(client->async_cancel_all_goals().get(), response);
}
