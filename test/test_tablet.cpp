// The tablet bridge: the page shown and hidden, messages for it raised in
// ALMemory, and its answers published on ROS.

#include <chrono>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <naoqi_bridge_msgs/srv/set_string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "fake_naoqi.hpp"
#include "services/tablet.hpp"
#include "test_utils.hpp"

using naoqi::service::TabletService;
using naoqi_bridge_msgs::srv::SetString;
using namespace std::chrono_literals;

class TabletTest : public naoqi_test::RosTest
{
protected:
  bool logged(const std::string & call)
  {
    for (const auto & c : fake_.log.calls()) {
      if (c == call) {
        return true;
      }
    }
    return false;
  }

  void answer(const std::string & raw)
  {
    fake_.memory->insertData(TabletService::kAnswerEvent, qi::AnyValue::from(raw));
  }

  naoqi_test::FakeNaoqi fake_;
};

TEST_F(TabletTest, ShowsAndHidesThePageAndHidesItWhenTheDriverStops)
{
  {
    TabletService tablet("tablet", "/t", fake_.session);
    EXPECT_EQ(tablet.show("http://198.18.0.1/apps/pepper4dec-tablet/"), "");
    EXPECT_TRUE(logged("ALTabletService.showWebview(http://198.18.0.1/apps/pepper4dec-tablet/)"));
    EXPECT_EQ(tablet.show(""), "");
    EXPECT_TRUE(logged("ALTabletService.hideWebview()"));
    EXPECT_EQ(tablet.show("http://198.18.0.1/apps/pepper4dec-tablet/"), "");
  }
  int hides = 0;
  for (const auto & c : fake_.log.calls()) {
    hides += c == "ALTabletService.hideWebview()";
  }
  EXPECT_EQ(hides, 2);
}

TEST_F(TabletTest, RaisesWhatIsDisplayedForThePage)
{
  TabletService tablet("tablet", "/t", fake_.session);
  EXPECT_TRUE(tablet.display(R"({"subtitle":"Hello"})"));
  EXPECT_TRUE(logged(std::string("raiseEvent(") + TabletService::kDisplayEvent + ")"));
  EXPECT_EQ(
    fake_.memory->getData(TabletService::kDisplayEvent), R"({"subtitle":"Hello"})");
}

TEST_F(TabletTest, AnswerIsWhatFollowsTheSequence)
{
  EXPECT_EQ(TabletService::answerOf("17:yes"), "yes");
  EXPECT_EQ(TabletService::answerOf("18:exhibit:3"), "exhibit:3");
  EXPECT_EQ(TabletService::answerOf("no"), "no");
}

TEST_F(TabletTest, PublishesEachNewAnswerOnceAndNoOldOne)
{
  answer("3:yes");   // from before the driver started
  TabletService tablet("tablet", "/naoqi_driver_test/tablet", fake_.session);
  std::vector<std::string> answers;
  auto sub = node_->create_subscription<std_msgs::msg::String>(
    "/naoqi_driver_test/tablet/answer", 10,
    [&answers](const std_msgs::msg::String & msg) {answers.push_back(msg.data);});
  tablet.reset(node_.get());
  EXPECT_FALSE(tablet.pollAnswer());   // the old one was cleared
  answer("4:no");
  EXPECT_TRUE(tablet.pollAnswer());
  EXPECT_FALSE(tablet.pollAnswer());   // the same one again: not new
  answer("5:no");                      // the same answer, given again
  EXPECT_TRUE(tablet.pollAnswer());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (answers.size() < 2 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(50ms);
  }
  ASSERT_GE(answers.size(), 2u);
  EXPECT_EQ(answers[0], "no");
  EXPECT_EQ(answers[1], "no");
}

TEST_F(TabletTest, ShowPageServiceAnswersOverRos)
{
  TabletService tablet("tablet", "/naoqi_driver_test/tablet2", fake_.session);
  tablet.reset(node_.get());
  auto client = node_->create_client<SetString>("/naoqi_driver_test/tablet2/show_page");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  ASSERT_TRUE(client->wait_for_service(2s));
  auto req = std::make_shared<SetString::Request>();
  req->data = "";
  auto future = client->async_send_request(req);
  ASSERT_EQ(executor.spin_until_future_complete(future, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(future.get()->success);
  EXPECT_TRUE(logged("ALTabletService.hideWebview()"));
}
