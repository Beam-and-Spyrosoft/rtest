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
// @file      action_client_goal_handle_status_test.cpp
// @date      2026-12-31
//
// @brief     ClientGoalHandle::get_status() returns the status that was set (GitHub issue #140).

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

TEST(ActionClientGoalHandleStatus, GetStatusReturnsTheStatusThatWasSet)
{
  auto goal_handle = rtest::experimental::makeClientGoalHandle<Fibonacci>();
  EXPECT_EQ(goal_handle->get_status(), action_msgs::msg::GoalStatus::STATUS_UNKNOWN);

  goal_handle->set_status(action_msgs::msg::GoalStatus::STATUS_EXECUTING);
  EXPECT_EQ(goal_handle->get_status(), action_msgs::msg::GoalStatus::STATUS_EXECUTING);
}
