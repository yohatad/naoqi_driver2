// The system-volume service: set and read ALAudioDevice's output volume, and
// the volume from before the first set put back when the driver stops.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <gtest/gtest.h>
#include <naoqi_bridge_msgs/srv/get_float.hpp>
#include <naoqi_bridge_msgs/srv/set_float.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fake_naoqi.hpp"
#include "services/output_volume.hpp"
#include "test_utils.hpp"

using naoqi_bridge_msgs::srv::GetFloat;
using naoqi_bridge_msgs::srv::SetFloat;
using namespace std::chrono_literals;

class OutputVolumeTest : public naoqi_test::RosTest
{
protected:
  std::shared_ptr<SetFloat::Response> set(
    naoqi::service::OutputVolumeService & service, float volume)
  {
    auto req = std::make_shared<SetFloat::Request>();
    req->data = volume;
    auto resp = std::make_shared<SetFloat::Response>();
    service.set(req, resp);
    return resp;
  }

  naoqi_test::FakeNaoqi fake_;
};

TEST_F(OutputVolumeTest, SetsTheVolumeAndRestoresTheOriginalOnShutdown)
{
  fake_.audio_device->volume = 70;
  {
    naoqi::service::OutputVolumeService service("v", "/set_v", "/get_v", fake_.session);
    EXPECT_TRUE(set(service, 85.4F)->success);
    EXPECT_EQ(fake_.audio_device->volume, 85);
    // A second set does not make 85 the volume to restore
    EXPECT_TRUE(set(service, 40.0F)->success);
    EXPECT_EQ(fake_.audio_device->volume, 40);
  }
  EXPECT_EQ(fake_.audio_device->volume, 70);
}

TEST_F(OutputVolumeTest, LeavesTheVolumeAloneWhenNeverSet)
{
  fake_.audio_device->volume = 55;
  {
    naoqi::service::OutputVolumeService service("v", "/set_v", "/get_v", fake_.session);
  }
  EXPECT_EQ(fake_.audio_device->volume, 55);
  for (const auto & call : fake_.log.calls()) {
    EXPECT_EQ(call.find("ALAudioDevice.setOutputVolume"), std::string::npos) << call;
  }
}

TEST_F(OutputVolumeTest, RejectsAVolumeOutsideZeroToHundred)
{
  naoqi::service::OutputVolumeService service("v", "/set_v", "/get_v", fake_.session);
  fake_.audio_device->volume = 60;
  EXPECT_FALSE(set(service, 120.0F)->success);
  EXPECT_FALSE(set(service, -1.0F)->success);
  EXPECT_FALSE(set(service, std::nanf(""))->success);
  EXPECT_EQ(fake_.audio_device->volume, 60);
}

TEST_F(OutputVolumeTest, AnswersOverRos)
{
  naoqi::service::OutputVolumeService service(
    "v", "/naoqi_driver_test/set_volume", "/naoqi_driver_test/get_volume", fake_.session);
  service.reset(node_.get());
  fake_.audio_device->volume = 64;
  auto client = node_->create_client<GetFloat>("/naoqi_driver_test/get_volume");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  ASSERT_TRUE(client->wait_for_service(2s));
  auto future = client->async_send_request(std::make_shared<GetFloat::Request>());
  ASSERT_EQ(executor.spin_until_future_complete(future, 2s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FLOAT_EQ(future.get()->data, 64.0F);
}
