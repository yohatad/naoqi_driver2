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

#include "output_volume.hpp"

#include <cmath>
#include <exception>

#include <naoqi_driver/ros_helpers.hpp>

namespace naoqi
{
namespace service
{

namespace
{
// A call to NAOqi waits this long at most: the driver must not hang on
// shutdown if the robot no longer answers.
constexpr int kCallTimeoutMs = 2000;

qi::AnyObject audioDevice(const qi::SessionPtr & session)
{
  return session->service("ALAudioDevice").value(kCallTimeoutMs);
}
}  // namespace

OutputVolumeService::OutputVolumeService(
  const std::string & name, const std::string & topic, const std::string & get_topic,
  const qi::SessionPtr & session)
: name_(name),
  topic_(topic),
  get_topic_(get_topic),
  session_(session)
{}

OutputVolumeService::~OutputVolumeService()
{
  restore();
}

void OutputVolumeService::reset(rclcpp::Node * node)
{
  set_service_ = node->create_service<naoqi_bridge_msgs::srv::SetFloat>(
    topic_,
    std::bind(&OutputVolumeService::set, this, std::placeholders::_1, std::placeholders::_2));
  get_service_ = node->create_service<naoqi_bridge_msgs::srv::GetFloat>(
    get_topic_,
    std::bind(&OutputVolumeService::get, this, std::placeholders::_1, std::placeholders::_2));
}

void OutputVolumeService::set(
  const std::shared_ptr<naoqi_bridge_msgs::srv::SetFloat::Request> req,
  std::shared_ptr<naoqi_bridge_msgs::srv::SetFloat::Response> resp)
{
  if (!std::isfinite(req->data) || req->data < 0.0F || req->data > 100.0F) {
    resp->success = false;
    resp->message = "the volume is a percentage, 0-100";
    return;
  }
  const int volume = static_cast<int>(std::lround(req->data));
  try {
    qi::AnyObject audio = audioDevice(session_);
    std::lock_guard<std::mutex> lock(mutex_);
    if (!original_) {
      original_ = audio.call<int>("getOutputVolume");
    }
    audio.call<void>("setOutputVolume", volume);
    resp->success = true;
    resp->message = "volume " + std::to_string(volume) + " % (was " +
      std::to_string(*original_) + " % when the driver started; restored on shutdown)";
    RCLCPP_INFO_STREAM(
      naoqi::helpers::Node::get_logger(),
      "System volume set to " << volume << " %");
  } catch (const std::exception & e) {
    resp->success = false;
    resp->message = std::string("ALAudioDevice: ") + e.what();
  }
}

void OutputVolumeService::get(
  const std::shared_ptr<naoqi_bridge_msgs::srv::GetFloat::Request>,
  std::shared_ptr<naoqi_bridge_msgs::srv::GetFloat::Response> resp)
{
  try {
    resp->data = static_cast<float>(audioDevice(session_).call<int>("getOutputVolume"));
  } catch (const std::exception & e) {
    resp->data = -1.0F;
    resp->message = std::string("ALAudioDevice: ") + e.what();
  }
}

bool OutputVolumeService::restore()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!original_) {
    return true;
  }
  try {
    qi::Future<void> done =
      audioDevice(session_).async<void>("setOutputVolume", *original_);
    if (done.wait(kCallTimeoutMs) != qi::FutureState_FinishedWithValue) {
      return false;
    }
    RCLCPP_INFO_STREAM(
      naoqi::helpers::Node::get_logger(), "System volume restored to " << *original_ << " %");
    original_.reset();
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

}  // namespace service
}  // namespace naoqi
