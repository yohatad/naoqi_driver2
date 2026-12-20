#include "led.hpp"
#include "led_validation.hpp"
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <chrono>
#include <iterator>
#include <map>
#include <mutex>
#include <string>
#include <thread>

using RunLed = naoqi_bridge_msgs::action::RunLed;
using RunLedGoalHandle = rclcpp_action::ServerGoalHandle<RunLed>;

namespace naoqi
{
namespace action
{
namespace
{
// How long a finished goal is kept for clients asking for its result. The default, 15 min,
// piles up thousands of goals under an eye animation.
constexpr std::chrono::seconds kResultTimeout{10};
// After a goal's own duration: more than kResultTimeout, as a fade can start late.
constexpr std::chrono::seconds kRemembered{60};

struct LedState
{
  LedState(rclcpp::Node * node, qi::SessionPtr session)
  : node(node),
    session(std::move(session)),
    logger(node->get_logger())
  {}

  rclcpp::Node * node;
  qi::SessionPtr session;
  rclcpp::Logger logger;
  std::mutex mutex;
  // One goal at a time per target; goals on different targets run together.
  std::map<std::string, std::shared_ptr<RunLedGoalHandle>> running_goals;
  // IDs of accepted goals, and until when rclcpp_action may still know them (kRemembered).
  std::map<rclcpp_action::GoalUUID, std::chrono::steady_clock::time_point> accepted_ids;
  GoalWorker worker;  // joined at shutdown; see goal_worker.hpp
};

rclcpp_action::GoalResponse handleGoal(
  std::shared_ptr<LedState> state,
  const rclcpp_action::GoalUUID & uuid,
  const std::shared_ptr<const RunLed::Goal> goal)
{
  std::string goal_id = rclcpp_action::to_string(uuid);
  RCLCPP_DEBUG(state->logger, "Received RunLed goal request %s", goal_id.c_str());

  const std::string error = validateLedGoal(*goal);
  if (!error.empty()) {
    RCLCPP_WARN(state->logger, "Rejected RunLed request %s: %s", goal_id.c_str(), error.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  std::lock_guard<std::mutex> lock(state->mutex);
  const auto running = state->running_goals.find(goal->target);
  if (running != state->running_goals.end()) {
    RCLCPP_INFO(
      state->logger,
      "Rejected RunLed request %s: request %s is still running on %s",
      goal_id.c_str(),
      rclcpp_action::to_string(running->second->get_goal_id()).c_str(),
      goal->target.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Accepting an ID that rclcpp_action still knows throws out of the executor and ends the
  // driver. Clients that send from several threads do repeat IDs (seen on Pepper).
  const auto now = std::chrono::steady_clock::now();
  for (auto it = state->accepted_ids.begin(); it != state->accepted_ids.end(); ) {
    it = it->second < now ? state->accepted_ids.erase(it) : std::next(it);
  }
  const auto until = now + kRemembered +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<float>(std::clamp(goal->duration, 0.0f, 3600.0f)));
  if (!state->accepted_ids.emplace(uuid, until).second) {
    RCLCPP_WARN(state->logger, "Rejected RunLed request %s: repeated goal ID", goal_id.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse handleCancel(
  std::shared_ptr<LedState> state,
  const std::shared_ptr<RunLedGoalHandle> goal_handle)
{
  std::string goal_id = rclcpp_action::to_string(goal_handle->get_goal_id());
  RCLCPP_INFO(state->logger, "Received cancel request for RunLed %s", goal_id.c_str());

  const std::string target = goal_handle->get_goal()->target;
  std::lock_guard<std::mutex> lock(state->mutex);
  try {
    const auto running = state->running_goals.find(target);
    if (running != state->running_goals.end() && running->second == goal_handle) {
      auto leds = state->session->service("ALLeds").value();
      leds.call<void>("off", target);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(state->logger, "Failed to stop LED on cancel: %s", e.what());
  }

  return rclcpp_action::CancelResponse::ACCEPT;
}

void handleAccepted(
  std::shared_ptr<LedState> state,
  const std::shared_ptr<RunLedGoalHandle> goal_handle)
{
  // Claim the target before returning, so handleGoal rejects a concurrent goal on it.
  {
    std::lock_guard<std::mutex> lock(state->mutex);
    state->running_goals[goal_handle->get_goal()->target] = goal_handle;
  }

  state->worker.start(
    [state, goal_handle]() {
      std::string goal_id = rclcpp_action::to_string(goal_handle->get_goal_id());
      auto result = std::make_shared<RunLed::Result>();

      try {
        auto leds = state->session->service("ALLeds").value();
        const auto & goal = goal_handle->get_goal();
        const std::string & target = goal->target;
        const float intensity = goal->intensity;
        const auto & color = goal->color;
        const float duration = goal->duration;

        RCLCPP_DEBUG(
          state->logger, "RunLed: target=%s, mode=%d, duration=%.2f",
          target.c_str(), goal->mode, duration);

        // Started before the call: ALLeds' fades return only when the fade is over, and
        // waiting for the duration again would keep the target busy twice as long.
        const auto start = std::chrono::steady_clock::now();
        switch (goal->mode) {
          case RunLed::Goal::MODE_SET_INTENSITY:
            leds.call<void>("setIntensity", target, intensity);
            break;
          case RunLed::Goal::MODE_FADE_INTENSITY:
            leds.call<void>("fade", target, intensity, duration);
            break;
          case RunLed::Goal::MODE_RGB:
            leds.call<void>("fadeRGB", target, color.r, color.g, color.b, 0.0f);
            break;
          case RunLed::Goal::MODE_RGB_FADE:
            leds.call<void>("fadeRGB", target, color.r, color.g, color.b, duration);
            break;
          case RunLed::Goal::MODE_ON:
            leds.call<void>("on", target);
            break;
          case RunLed::Goal::MODE_OFF:
            leds.call<void>("off", target);
            break;
          default:
            throw std::runtime_error("Invalid LED mode: " + std::to_string(goal->mode));
        }

        // For fade modes, publish elapsed_time feedback for whatever is left of the duration.
        // handleCancel will call off() on the target to interrupt the fade early.
        if (duration > 0.0f &&
        (goal->mode == RunLed::Goal::MODE_FADE_INTENSITY ||
        goal->mode == RunLed::Goal::MODE_RGB_FADE))
        {
          const auto end = start + std::chrono::duration<float>(duration);

          while (std::chrono::steady_clock::now() < end) {
            if (goal_handle->is_canceling() || state->worker.stopping()) {break;}

            auto feedback = std::make_shared<RunLed::Feedback>();
            feedback->elapsed_time = std::chrono::duration<float>(
              std::chrono::steady_clock::now() - start).count();
            goal_handle->publish_feedback(feedback);

            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }

        std::lock_guard<std::mutex> lock(state->mutex);
        state->running_goals.erase(goal_handle->get_goal()->target);

        if (state->worker.stopping() && !goal_handle->is_canceling()) {
          result->success = false;
          result->message = "Driver shutting down";
          goal_handle->abort(result);
        } else if (goal_handle->is_canceling()) {
          result->success = false;
          result->message = "Cancelled";
          goal_handle->canceled(result);
          RCLCPP_INFO(state->logger, "RunLed %s cancelled", goal_id.c_str());
        } else {
          result->success = true;
          result->message = "OK";
          goal_handle->succeed(result);
          RCLCPP_DEBUG(state->logger, "RunLed %s completed", goal_id.c_str());
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(state->logger, "RunLed %s failed: %s", goal_id.c_str(), e.what());
        std::lock_guard<std::mutex> lock(state->mutex);
        state->running_goals.erase(goal_handle->get_goal()->target);
        result->success = false;
        result->message = e.what();
        goal_handle->abort(result);
      }
    });
}
}  // namespace

std::unique_ptr<ActionHandle>
createRunLedServer(rclcpp::Node * node, qi::SessionPtr session)
{
  namespace ph = std::placeholders;
  auto state = std::make_shared<LedState>(node, std::move(session));
  rcl_action_server_options_t options = rcl_action_server_get_default_options();
  options.result_timeout.nanoseconds = std::chrono::nanoseconds(kResultTimeout).count();
  auto server = rclcpp_action::create_server<RunLed>(
    node, "naoqi_driver/run_led",
    std::bind(handleGoal, state, ph::_1, ph::_2),
    std::bind(handleCancel, state, ph::_1),
    std::bind(handleAccepted, state, ph::_1),
    options
  );
  // A fade goal polls stopping() every 100 ms, so joining is quick.
  return std::make_unique<ActionHandle>(server, [state]() {state->worker.shutdown();});
}

}  // namespace action
}  // namespace naoqi
