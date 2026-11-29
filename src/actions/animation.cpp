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

#include "animation.hpp"

#include <chrono>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>

using RunBehavior = naoqi_bridge_msgs::action::RunBehavior;
using AnimationGoalHandle = rclcpp_action::ServerGoalHandle<RunBehavior>;

namespace naoqi
{
namespace action
{
namespace
{
struct AnimationState
{
  AnimationState(rclcpp::Node * node, qi::SessionPtr session)
  : node(node),
    session(std::move(session)),
    logger(node->get_logger())
  {}

  rclcpp::Node * node;
  qi::SessionPtr session;
  rclcpp::Logger logger;
  std::mutex mutex;
  std::shared_ptr<AnimationGoalHandle> current_goal;
  GoalWorker worker;  // joined at shutdown; see goal_worker.hpp
};

/**
 * Stops a running animation with ALBehaviorManager.stopBehavior, which ends it
 * within about 0.1 s on NAOqi 2.5. Cancelling the future of ALAnimationPlayer.run
 * is not enough there: it stops the animation from a session on the robot, but
 * from this driver's libqi the cancel does not reach NAOqi 2.5, and the
 * animation played on (measured on Pepper, 2026-11-29). The future is still
 * cancelled, for NAOqi versions where that works. The arms stay where they
 * stopped; returning them to a rest pose is the caller's choice.
 */
void stopAnimation(
  AnimationState & state, qi::Future<void> & running, const std::string & name)
{
  running.cancel();
  try {
    state.session->service("ALBehaviorManager").value().call<void>("stopBehavior", name);
  } catch (const std::exception & e) {
    RCLCPP_WARN(state.logger, "run_animation: stopBehavior(%s): %s", name.c_str(), e.what());
  }
  if (running.wait(2000) == qi::FutureState_Running) {
    RCLCPP_WARN(state.logger, "run_animation: %s did not stop", name.c_str());
  }
}

rclcpp_action::GoalResponse handleGoal(
  std::shared_ptr<AnimationState> state,
  const rclcpp_action::GoalUUID & uuid,
  const std::shared_ptr<const RunBehavior::Goal> goal)
{
  const std::string goal_id = rclcpp_action::to_string(uuid);
  const std::string error = validateAnimationName(goal->behavior);
  if (!error.empty()) {
    RCLCPP_WARN(
      state->logger, "Rejected run_animation request %s: %s", goal_id.c_str(), error.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  std::lock_guard<std::mutex> lock(state->mutex);
  if (state->current_goal) {
    RCLCPP_INFO(
      state->logger, "Rejected run_animation request %s: %s is still playing",
      goal_id.c_str(), state->current_goal->get_goal()->behavior.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handleCancel(
  std::shared_ptr<AnimationState> state,
  const std::shared_ptr<AnimationGoalHandle> goal_handle)
{
  RCLCPP_DEBUG(
    state->logger, "Cancel request for run_animation %s",
    rclcpp_action::to_string(goal_handle->get_goal_id()).c_str());
  // The goal thread sees is_canceling() and stops the animation.
  return rclcpp_action::CancelResponse::ACCEPT;
}

void handleAccepted(
  std::shared_ptr<AnimationState> state,
  const std::shared_ptr<AnimationGoalHandle> goal_handle)
{
  // Claim the goal before returning, so handleGoal rejects a concurrent one.
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->current_goal = goal_handle;
  }

  state->worker.start(
    [state, goal_handle]() {
      const std::string goal_id = rclcpp_action::to_string(goal_handle->get_goal_id());
      const std::string name = goal_handle->get_goal()->behavior;
      auto result = std::make_shared<RunBehavior::Result>();
      bool failed = false;
      try {
        auto player = state->session->service("ALAnimationPlayer").value();
        RCLCPP_DEBUG(state->logger, "run_animation: playing %s", name.c_str());
        qi::Future<void> running = player.async<void>("run", name);
        bool stopped = false;
        while (running.wait(50) == qi::FutureState_Running) {
          if (goal_handle->is_canceling() || state->worker.stopping()) {
            stopAnimation(*state, running, name);
            stopped = true;
            break;
          }
        }
        if (!stopped && running.hasError()) {
          RCLCPP_ERROR(
            state->logger, "run_animation %s (%s) failed: %s", goal_id.c_str(), name.c_str(),
            running.error().c_str());
          failed = true;
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          state->logger, "run_animation %s (%s) failed: %s", goal_id.c_str(), name.c_str(),
          e.what());
        failed = true;
      }

      std::lock_guard<std::mutex> lock(state->mutex);
      state->current_goal.reset();
      if (goal_handle->is_canceling()) {
        goal_handle->canceled(result);
      } else if (failed || state->worker.stopping()) {
        goal_handle->abort(result);
      } else {
        goal_handle->succeed(result);
      }
    });
}
}  // namespace

std::unique_ptr<ActionHandle>
createRunAnimationServer(rclcpp::Node * node, qi::SessionPtr session)
{
  namespace ph = std::placeholders;
  auto state = std::make_shared<AnimationState>(node, std::move(session));
  auto server = rclcpp_action::create_server<RunBehavior>(
    node, "naoqi_driver/run_animation",
    std::bind(handleGoal, state, ph::_1, ph::_2),
    std::bind(handleCancel, state, ph::_1),
    std::bind(handleAccepted, state, ph::_1)
  );
  // The goal thread polls stopping() every 50 ms and stops the animation.
  return std::make_unique<ActionHandle>(server, [state]() {state->worker.shutdown();});
}

}  // namespace action
}  // namespace naoqi
