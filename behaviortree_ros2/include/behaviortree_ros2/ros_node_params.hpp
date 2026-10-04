// Copyright (c) 2023 Davide Faconti, Unmanned Life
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

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <string>
#include <chrono>
#include <functional>
#include <memory>

namespace BT
{

struct RosNodeParams
{
  std::weak_ptr<rclcpp::Node> nh;

  // This has different meaning based on the context:
  //
  // - RosActionNode: name of the action server
  // - RosServiceNode: name of the service
  // - RosTopicPubNode: name of the topic to publish to
  // - RosTopicSubNode: name of the topic to subscribe to
  std::string default_port_value;

  // parameters used only by service client and action clients

  // timeout when sending a request
  std::chrono::milliseconds server_timeout = std::chrono::milliseconds(1000);
  // timeout used when detecting the server the first time
  std::chrono::milliseconds wait_for_server_timeout = std::chrono::milliseconds(500);

  // Number of transparent internal re-sends attempted when the server refuses,
  // times out on, or is briefly unready when accepting a goal (RosActionNode) or
  // request (RosServiceNode). These are transport-level acceptance glitches, NOT
  // real action/service failures: the node keeps returning RUNNING while it
  // re-sends, so the parent BT node never sees a spurious FAILURE. Once the
  // budget is exhausted, the real onFailure(...) fires so genuine fallbacks work.
  // Set to 0 to disable and restore the stock fail-fast behavior.
  int goal_resend_attempts = 3;
  // Delay between internal re-send attempts (non-blocking, gated on the node
  // clock across ticks).
  std::chrono::milliseconds goal_resend_delay = std::chrono::milliseconds(100);

  // Optional send gate, shared by every node built from these params. While it
  // returns false, a RosActionNode or RosServiceNode that is about to send a goal
  // or request (a fresh start, or a scheduled re-send) holds instead: it stays
  // RUNNING with nothing in flight and asks again on its next tick. It is never
  // consulted for a goal already sent, and a cancel is never gated. Empty = always
  // send (stock behavior).
  std::function<bool()> may_send;

  RosNodeParams() = default;
  RosNodeParams(std::shared_ptr<rclcpp::Node> node) : nh(node)
  {}
  RosNodeParams(std::shared_ptr<rclcpp::Node> node, const std::string& port_name)
    : nh(node), default_port_value(port_name)
  {}
};

}  // namespace BT
