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

#include "tablet.hpp"

#include <chrono>
#include <exception>

#include <naoqi_driver/ros_helpers.hpp>

namespace naoqi
{
namespace service
{

namespace
{
// No NAOqi call may hold the driver longer, at shutdown above all.
constexpr int kCallTimeoutMs = 2000;
}  // namespace

TabletService::TabletService(
  const std::string & name, const std::string & prefix, const qi::SessionPtr & session)
: name_(name),
  prefix_(prefix),
  session_(session)
{}

TabletService::~TabletService()
{
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    if (shown_) {
      session_->service("ALTabletService").value(kCallTimeoutMs)
      .async<bool>("hideWebview").wait(kCallTimeoutMs);
    }
  } catch (const std::exception &) {
    // NAOqi gone already: nothing left to clean up on the tablet.
  }
}

void TabletService::reset(rclcpp::Node * node)
{
  show_service_ = node->create_service<naoqi_bridge_msgs::srv::SetString>(
    prefix_ + "/show_page",
    std::bind(&TabletService::showPage, this, std::placeholders::_1, std::placeholders::_2));
  display_sub_ = node->create_subscription<std_msgs::msg::String>(
    prefix_ + "/display", rclcpp::QoS(10),
    [this](const std_msgs::msg::String & msg) {display(msg.data);});
  answer_pub_ = node->create_publisher<std_msgs::msg::String>(prefix_ + "/answer", 10);
  // An answer left from before the driver started is no answer to this one.
  try {
    session_->service("ALMemory").value(kCallTimeoutMs)
    .call<void>("insertData", kAnswerEvent, qi::AnyValue::from(std::string()));
  } catch (const std::exception &) {
  }
  answer_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(kAnswerPollMs), [this] {pollAnswer();});

  if (!node->has_parameter("tablet_url")) {
    node->declare_parameter<std::string>("tablet_url", "");
  }
  const std::string url = node->get_parameter("tablet_url").as_string();
  if (!url.empty()) {
    const std::string error = show(url);
    if (!error.empty()) {
      RCLCPP_WARN_STREAM(
        naoqi::helpers::Node::get_logger(), "Tablet: could not show " << url << ": " << error);
    }
  }
}

void TabletService::showPage(
  const std::shared_ptr<naoqi_bridge_msgs::srv::SetString::Request> req,
  std::shared_ptr<naoqi_bridge_msgs::srv::SetString::Response> resp)
{
  const std::string error = show(req->data);
  resp->success = error.empty();
  if (!error.empty()) {   // SetString has no message: the reason goes to the log
    RCLCPP_WARN_STREAM(
      naoqi::helpers::Node::get_logger(),
      "Tablet: could not show '" << req->data << "': " << error);
  }
}

std::string TabletService::show(const std::string & url)
{
  try {
    qi::AnyObject tablet = session_->service("ALTabletService").value(kCallTimeoutMs);
    std::lock_guard<std::mutex> lock(mutex_);
    if (url.empty()) {
      tablet.call<bool>("hideWebview");
      shown_ = false;
      return "";
    }
    if (!tablet.call<bool>("showWebview", url)) {
      return "ALTabletService refused the page";
    }
    shown_ = true;
    RCLCPP_INFO_STREAM(naoqi::helpers::Node::get_logger(), "Tablet: showing " << url);
    return "";
  } catch (const std::exception & e) {
    return std::string("ALTabletService: ") + e.what();
  }
}

bool TabletService::display(const std::string & text)
{
  try {
    session_->service("ALMemory").value(kCallTimeoutMs)
    .call<void>("raiseEvent", kDisplayEvent, qi::AnyValue::from(text));
    return true;
  } catch (const std::exception & e) {
    RCLCPP_WARN_STREAM(
      naoqi::helpers::Node::get_logger(),
      "Tablet: could not pass a message to the page: " << e.what());
    return false;
  }
}

std::string TabletService::answerOf(const std::string & raw)
{
  const auto colon = raw.find(':');
  return colon == std::string::npos ? raw : raw.substr(colon + 1);
}

bool TabletService::pollAnswer()
{
  std::string raw;
  try {
    qi::Future<qi::AnyValue> value = session_->service("ALMemory").value(kCallTimeoutMs)
      .async<qi::AnyValue>("getData", kAnswerEvent);
    if (value.wait(kCallTimeoutMs) != qi::FutureState_FinishedWithValue) {
      return false;
    }
    raw = value.value().toString();
  } catch (const std::exception &) {
    return false;   // no answer yet (the key does not exist), or NAOqi away
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (raw == last_answer_) {
      return false;
    }
    last_answer_ = raw;
    if (raw.empty()) {
      return false;
    }
  }
  std_msgs::msg::String msg;
  msg.data = answerOf(raw);
  answer_pub_->publish(msg);
  return true;
}

}  // namespace service
}  // namespace naoqi
