/*
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#ifndef ANIMATION_ACTION_HPP
#define ANIMATION_ACTION_HPP

#include <memory>
#include <string>

#include "actions/goal_worker.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <qi/session.hpp>
#include <naoqi_bridge_msgs/action/run_behavior.hpp>

namespace naoqi
{
namespace action
{

/**
 * Checks an animation name before it reaches ALAnimationPlayer. Only the robot's
 * animation library ("animations/...") is accepted: ALAnimationPlayer.run would
 * also start any installed behavior, which can do anything. Empty = valid.
 */
inline std::string validateAnimationName(const std::string & name)
{
  const std::string prefix = "animations/";
  if (name.rfind(prefix, 0) != 0 || name.size() == prefix.size()) {
    return "not an animation (must start with \"animations/\"): \"" + name + "\"";
  }
  if (name.find("..") != std::string::npos) {
    return "\"..\" is not allowed in an animation name";
  }
  return "";
}

/**
 * The animation action server, naoqi_driver/run_animation
 * (naoqi_bridge_msgs/RunBehavior, goal.behavior = animation name, for example
 * "animations/Stand/Gestures/Explain_1"). Plays it with ALAnimationPlayer.run;
 * a cancel stops it (ALBehaviorManager.stopBehavior, about 0.1 s). One goal at
 * a time; destroying the handle stops it too.
 */
std::unique_ptr<ActionHandle>
createRunAnimationServer(rclcpp::Node * node, qi::SessionPtr session);

}  // namespace action
}  // namespace naoqi

#endif  // ANIMATION_ACTION_HPP
