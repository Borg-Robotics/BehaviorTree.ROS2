// Copyright (c) 2026 Borg Robotics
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

namespace BT
{

/**
 * @brief Implemented by RosActionNode and RosServiceNode, so that code walking a
 * tree can ask whether a node has a goal or request outstanding without knowing
 * its interface type.
 *
 * Call it from the thread that ticks the tree.
 */
class RosRequestStatus
{
public:
  virtual ~RosRequestStatus() = default;

  /// True from the moment a goal or request is sent until a tick has processed its
  /// outcome. False while the node holds a send (RosNodeParams::may_send), while it
  /// waits out a goal_resend_delay, and whenever it is not RUNNING.
  virtual bool requestInFlight() const = 0;
};

}  // namespace BT
