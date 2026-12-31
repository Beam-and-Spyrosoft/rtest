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
// @file      service_client_api_test.cpp
// @date      2026-12-31
//
// @brief     rclcpp::Client mock accepts code written against the rclcpp::Client API (GitHub issue #142).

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

using Milliseconds = std::chrono::duration<int64_t, std::milli>;

TEST(ServiceClientApi, HasTheFutureAliasesOfRclcpp)
{
  using Client = rclcpp::Client<SetBool>;
  ::testing::StaticAssertTypeEq<Client::Future, std::future<SetBool::Response::SharedPtr>>();
  ::testing::
    StaticAssertTypeEq<Client::SharedFuture, std::shared_future<SetBool::Response::SharedPtr>>();
  ::testing::StaticAssertTypeEq<
    Client::SharedFutureWithRequest,
    std::shared_future<std::pair<SetBool::Request::SharedPtr, SetBool::Response::SharedPtr>>>();
}

TEST(ServiceClientApi, AcceptsACallbackThatTakesSharedFuture)
{
  using Client = rclcpp::Client<SetBool>;
  auto node = std::make_shared<rclcpp::Node>("service_client_api_node");
  auto client = node->create_client<SetBool>("set_bool");
  auto mock = rtest::findServiceClient<SetBool>(node, "set_bool");
  ASSERT_TRUE(mock);

  auto response = std::make_shared<SetBool::Response>();
  std::promise<SetBool::Response::SharedPtr> promise;
  promise.set_value(response);
  Client::SharedFuture future = promise.get_future().share();
  EXPECT_CALL(*mock, async_send_request_with_callback(::testing::_, ::testing::_))
    .WillOnce([&future](Client::SharedRequest, Client::CallbackType callback) {
      callback(future);
      return Client::SharedFutureAndRequestId(future, 1);
    });

  SetBool::Response::SharedPtr received;
  client->async_send_request(
    std::make_shared<SetBool::Request>(),
    [&received](Client::SharedFuture result) { received = result.get(); });

  EXPECT_EQ(received, response);
}

TEST(ServiceClientApi, WaitForServiceWithoutTimeoutWaitsForever)
{
  auto node = std::make_shared<rclcpp::Node>("service_client_api_node");
  auto client = node->create_client<SetBool>("set_bool");
  auto mock = rtest::findServiceClient<SetBool>(node, "set_bool");
  ASSERT_TRUE(mock);

  EXPECT_CALL(*mock, wait_for_service(Milliseconds(-1))).WillOnce(::testing::Return(true));

  EXPECT_TRUE(client->wait_for_service());
}

TEST(ServiceClientApi, WaitForServiceAcceptsAnyDuration)
{
  auto node = std::make_shared<rclcpp::Node>("service_client_api_node");
  auto client = node->create_client<SetBool>("set_bool");
  auto mock = rtest::findServiceClient<SetBool>(node, "set_bool");
  ASSERT_TRUE(mock);

  EXPECT_CALL(*mock, wait_for_service(Milliseconds(500)))
    .Times(2)
    .WillRepeatedly(::testing::Return(true));
  EXPECT_CALL(*mock, wait_for_service(Milliseconds(2000))).WillOnce(::testing::Return(false));

  EXPECT_TRUE(client->wait_for_service(std::chrono::duration<double>(0.5)));
  EXPECT_TRUE(client->wait_for_service(std::chrono::milliseconds(500)));
  EXPECT_FALSE(client->wait_for_service(std::chrono::seconds(2)));
}
