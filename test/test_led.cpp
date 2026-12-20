// The run_led action against the fake NAOqi: one goal at a time per target, and goals on
// different targets together, as animate_behavior's eye animation sends them.

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <naoqi_bridge_msgs/action/run_led.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "actions/led.hpp"
#include "fake_naoqi.hpp"
#include "test_utils.hpp"

using RunLed = naoqi_bridge_msgs::action::RunLed;
using GoalHandle = rclcpp_action::ClientGoalHandle<RunLed>;
using namespace std::chrono_literals;

class LedTest : public naoqi_test::RosTest
{
protected:
  void SetUp() override
  {
    server_ = naoqi::action::createRunLedServer(node_.get(), fake_.session);
    client_ = rclcpp_action::create_client<RunLed>(node_, "naoqi_driver/run_led");
    executor_.add_node(node_);
    spinner_ = std::thread([this] {executor_.spin();});
    ASSERT_TRUE(client_->wait_for_action_server(5s));
  }

  void TearDown() override
  {
    executor_.cancel();
    spinner_.join();
    executor_.remove_node(node_);
    server_.reset();
  }

  std::shared_future<GoalHandle::SharedPtr> send(
    const std::string & target, float duration, uint8_t mode = RunLed::Goal::MODE_RGB_FADE)
  {
    RunLed::Goal goal;
    goal.target = target;
    goal.mode = mode;
    goal.color.r = goal.color.g = goal.color.b = 1.0f;
    goal.duration = duration;
    return client_->async_send_goal(goal);
  }

  /** The goal's handle; nullptr if it was rejected. */
  GoalHandle::SharedPtr answer(std::shared_future<GoalHandle::SharedPtr> future)
  {
    if (future.wait_for(5s) != std::future_status::ready) {
      ADD_FAILURE() << "no answer to the goal";
      return nullptr;
    }
    return future.get();
  }

  rclcpp_action::ResultCode resultOf(const GoalHandle::SharedPtr & goal)
  {
    auto result = client_->async_get_result(goal);
    if (result.wait_for(5s) != std::future_status::ready) {
      ADD_FAILURE() << "no result";
      return rclcpp_action::ResultCode::UNKNOWN;
    }
    return result.get().code;
  }

  naoqi_test::FakeNaoqi fake_;
  std::unique_ptr<naoqi::action::ActionHandle> server_;
  rclcpp_action::Client<RunLed>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
};

TEST_F(LedTest, GoalsOnDifferentTargetsRunTogether)
{
  const std::vector<std::string> targets = {
    "FaceLedRight0", "FaceLedRight2", "FaceLedLeft0", "FaceLedLeft2"};
  std::vector<std::shared_future<GoalHandle::SharedPtr>> sent;
  for (const auto & target : targets) {
    sent.push_back(send(target, 0.5f));
  }
  std::vector<GoalHandle::SharedPtr> goals;
  for (auto & future : sent) {
    goals.push_back(answer(future));
    ASSERT_TRUE(goals.back());
  }
  for (const auto & goal : goals) {
    EXPECT_EQ(resultOf(goal), rclcpp_action::ResultCode::SUCCEEDED);
  }
  for (const auto & target : targets) {
    EXPECT_EQ(fake_.log.count("ALLeds.fadeRGB(" + target + ","), 1u);
  }
}

TEST_F(LedTest, RejectsASecondGoalOnABusyTarget)
{
  auto first = answer(send("FaceLedRight0", 1.0f));
  ASSERT_TRUE(first);
  EXPECT_FALSE(answer(send("FaceLedRight0", 0.1f)));
  EXPECT_EQ(resultOf(first), rclcpp_action::ResultCode::SUCCEEDED);
  // The target is free again.
  auto next = answer(send("FaceLedRight0", 0.1f));
  ASSERT_TRUE(next);
  EXPECT_EQ(resultOf(next), rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(LedTest, CancelTurnsOffOnlyItsOwnTarget)
{
  auto cancelled = answer(send("FaceLedRight0", 4.0f));
  auto other = answer(send("FaceLedLeft0", 0.8f));
  ASSERT_TRUE(cancelled);
  ASSERT_TRUE(other);
  client_->async_cancel_goal(cancelled);
  EXPECT_EQ(resultOf(cancelled), rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(resultOf(other), rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(fake_.log.count("ALLeds.off(FaceLedRight0)"), 1u);
  EXPECT_EQ(fake_.log.count("ALLeds.off(FaceLedLeft0)"), 0u);
}

TEST_F(LedTest, AFadeThatBlocksIsNotWaitedForTwice)
{
  fake_.leds->fade_blocks->store(true);
  const auto start = std::chrono::steady_clock::now();
  auto goal = answer(send("FaceLedRight0", 1.0f));
  ASSERT_TRUE(goal);
  EXPECT_EQ(resultOf(goal), rclcpp_action::ResultCode::SUCCEEDED);
  const auto took = std::chrono::steady_clock::now() - start;
  EXPECT_GE(took, 950ms);
  EXPECT_LT(took, 1700ms);
}

// rclcpp_action throws out of spin() when it accepts an ID it still knows.
TEST_F(LedTest, ARepeatedGoalIdIsRejectedAndTheServerGoesOn)
{
  using SendGoal = RunLed::Impl::SendGoalService;
  auto raw = node_->create_client<SendGoal>("naoqi_driver/run_led/_action/send_goal");
  ASSERT_TRUE(raw->wait_for_service(5s));
  auto request = std::make_shared<SendGoal::Request>();
  request->goal_id.uuid.fill(7);
  request->goal.mode = RunLed::Goal::MODE_RGB_FADE;
  request->goal.duration = 0.1f;
  std::vector<bool> accepted;
  for (const auto * target : {"FaceLedRight0", "FaceLedLeft0"}) {
    request->goal.target = target;
    auto answer = raw->async_send_request(request);
    ASSERT_EQ(answer.wait_for(5s), std::future_status::ready);
    accepted.push_back(answer.get()->accepted);
  }
  EXPECT_EQ(accepted, (std::vector<bool>{true, false}));
  auto next = answer(send("FaceLedLeft0", 0.1f));
  ASSERT_TRUE(next);
  EXPECT_EQ(resultOf(next), rclcpp_action::ResultCode::SUCCEEDED);
}
