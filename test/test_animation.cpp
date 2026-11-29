// The run_animation action against the fake NAOqi. On NAOqi 2.5 a cancelled future of
// ALAnimationPlayer.run does not stop the animation for this driver (measured on Pepper);
// ALBehaviorManager.stopBehavior does, and the action relies on it.

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <naoqi_bridge_msgs/action/run_behavior.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "actions/animation.hpp"
#include "fake_naoqi.hpp"
#include "test_utils.hpp"

using RunBehavior = naoqi_bridge_msgs::action::RunBehavior;
using GoalHandle = rclcpp_action::ClientGoalHandle<RunBehavior>;
using naoqi::action::validateAnimationName;
using namespace std::chrono_literals;

namespace
{
const char * kExplain = "animations/Stand/Gestures/Explain_1";
}

TEST(AnimationName, OnlyTheAnimationLibraryIsAccepted)
{
  EXPECT_EQ(validateAnimationName(kExplain), "");
  EXPECT_EQ(validateAnimationName("animations/Stand/BodyTalk/BodyTalk_1"), "");
  EXPECT_NE(validateAnimationName(""), "");
  EXPECT_NE(validateAnimationName("animations/"), "");
  EXPECT_NE(validateAnimationName("my-app/behavior_1"), "");
  EXPECT_NE(validateAnimationName("animations/../my-app/behavior_1"), "");
}

class AnimationTest : public naoqi_test::RosTest
{
protected:
  void SetUp() override
  {
    server_ = naoqi::action::createRunAnimationServer(node_.get(), fake_.session);
    client_ = rclcpp_action::create_client<RunBehavior>(node_, "naoqi_driver/run_animation");
    executor_.add_node(node_);
    spinner_ = std::thread([this] {executor_.spin();});
    ASSERT_TRUE(client_->wait_for_action_server(5s));
  }

  void TearDown() override
  {
    stopSpinning();
    server_.reset();
  }

  void stopSpinning()
  {
    if (!spinner_.joinable()) {
      return;
    }
    executor_.cancel();
    spinner_.join();
    executor_.remove_node(node_);
  }

  /** Sends a goal; nullptr if it was rejected. */
  GoalHandle::SharedPtr play(const std::string & name)
  {
    RunBehavior::Goal goal;
    goal.behavior = name;
    auto future = client_->async_send_goal(goal);
    if (future.wait_for(5s) != std::future_status::ready) {
      return nullptr;
    }
    return future.get();
  }

  naoqi_test::FakeNaoqi fake_;
  std::unique_ptr<naoqi::action::ActionHandle> server_;
  rclcpp_action::Client<RunBehavior>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_;
};

TEST_F(AnimationTest, SucceedsWhenTheAnimationEnds)
{
  auto goal = play(kExplain);
  ASSERT_TRUE(goal);
  auto result = client_->async_get_result(goal);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(fake_.log.count(std::string("ALAnimationPlayer.run(") + kExplain + ")"), 1u);
}

TEST_F(AnimationTest, RejectsWhatIsNotAnAnimation)
{
  EXPECT_FALSE(play("my-app/behavior_1"));
  EXPECT_EQ(fake_.log.count("ALAnimationPlayer.run("), 0u);
}

TEST_F(AnimationTest, RejectsASecondGoalWhileOneIsPlaying)
{
  fake_.animation_player->duration_ms->store(5000);
  auto first = play(kExplain);
  ASSERT_TRUE(first);
  ASSERT_TRUE(fake_.log.waitFor("ALAnimationPlayer.run("));
  EXPECT_FALSE(play(kExplain));
  client_->async_cancel_goal(first);
}

TEST_F(AnimationTest, CancelStopsTheAnimation)
{
  fake_.animation_player->duration_ms->store(10000);
  auto goal = play(kExplain);
  ASSERT_TRUE(goal);
  ASSERT_TRUE(fake_.log.waitFor("ALAnimationPlayer.run("));
  auto result = client_->async_get_result(goal);
  const auto start = std::chrono::steady_clock::now();
  client_->async_cancel_goal(goal);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s) << "the animation did not stop";
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(fake_.log.count("ALAnimationPlayer.cancel()"), 1u);
}

TEST_F(AnimationTest, CancelStopsAnAnimationThatIgnoresTheCancelledFuture)
{
  // NAOqi 2.5 as seen from the driver: the stop must not wait for the future.
  fake_.animation_player->duration_ms->store(10000);
  fake_.animation_player->honour_cancel->store(false);
  auto goal = play(kExplain);
  ASSERT_TRUE(goal);
  ASSERT_TRUE(fake_.log.waitFor("ALAnimationPlayer.run("));
  auto result = client_->async_get_result(goal);
  const auto start = std::chrono::steady_clock::now();
  client_->async_cancel_goal(goal);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms) << "waited before stopping";
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(
    fake_.log.count(std::string("ALBehaviorManager.stopBehavior(") + kExplain + ")"), 1u);
}

TEST_F(AnimationTest, ShutdownStopsTheAnimation)
{
  fake_.animation_player->duration_ms->store(10000);
  fake_.animation_player->honour_cancel->store(false);
  auto goal = play(kExplain);
  ASSERT_TRUE(goal);
  ASSERT_TRUE(fake_.log.waitFor("ALAnimationPlayer.run("));
  stopSpinning();
  const auto start = std::chrono::steady_clock::now();
  server_.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s) << "the animation did not stop";
  EXPECT_EQ(
    fake_.log.count(std::string("ALBehaviorManager.stopBehavior(") + kExplain + ")"), 1u);
}
