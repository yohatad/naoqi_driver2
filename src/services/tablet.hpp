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

#ifndef TABLET_SERVICE_HPP
#define TABLET_SERVICE_HPP

#include <mutex>
#include <string>

#include <naoqi_driver/service/service.hpp>

#include <rclcpp/rclcpp.hpp>

#include <naoqi_bridge_msgs/srv/set_string.hpp>
#include <qi/session.hpp>
#include <std_msgs/msg/string.hpp>

namespace naoqi
{
namespace service
{

/**
 * Pepper's tablet, for a web page on it (one hosted on the robot, e.g.
 * http://198.18.0.1/apps/<app>/), between ROS and the page:
 *
 *   <prefix>/show_page (SetString): shows the URL on the tablet; "" hides it.
 *     The tablet_url parameter (default "": none) is shown at start.
 *   <prefix>/display (std_msgs/String, subscribed): each message, e.g. JSON
 *     for the page, raised as the ALMemory event kDisplayEvent, which the
 *     page subscribes to (and reads with getData when it loads).
 *   <prefix>/answer (std_msgs/String, published): what the page raises as
 *     the ALMemory event kAnswerEvent, e.g. a button's answer, as
 *     "<sequence>:<answer>" (the sequence tells two equal answers apart).
 *     Read with getData every kAnswerPollMs: this libqi cannot decode the
 *     subscriber objects NAOqi 2.5 returns.
 *
 * The page it showed is hidden again when the driver stops.
 */
class TabletService : public Service
{
public:
  static constexpr const char * kDisplayEvent = "Pepper4DEC/Tablet/Display";
  static constexpr const char * kAnswerEvent = "Pepper4DEC/Tablet/Answer";
  static constexpr int kAnswerPollMs = 100;

  TabletService(
    const std::string & name, const std::string & prefix, const qi::SessionPtr & session);

  /// Hides the page, if one was shown.
  ~TabletService() override;

  std::string name() const override
  {
    return name_;
  }

  std::string topic() const override
  {
    return prefix_ + "/show_page";
  }

  void reset(rclcpp::Node * node) override;

  void showPage(
    const std::shared_ptr<naoqi_bridge_msgs::srv::SetString::Request> req,
    std::shared_ptr<naoqi_bridge_msgs::srv::SetString::Response> resp);

  /// Shows url ("" hides the page); the error, or "" on success.
  std::string show(const std::string & url);

  /// Raises text as kDisplayEvent; false if ALMemory did not take it.
  bool display(const std::string & text);

  /// Publishes the page's answer if a new one is in ALMemory (the timer's
  /// work); true if it published one.
  bool pollAnswer();

  /// "<sequence>:<answer>" -> "<answer>"; text without a ':' as it is.
  static std::string answerOf(const std::string & raw);

private:
  const std::string name_;
  const std::string prefix_;
  const qi::SessionPtr session_;   // a copy: the driver's may go first

  std::mutex mutex_;
  bool shown_ = false;
  std::string last_answer_;      // cleared in ALMemory at start: no old answer

  rclcpp::Service<naoqi_bridge_msgs::srv::SetString>::SharedPtr show_service_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr display_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr answer_pub_;
  rclcpp::TimerBase::SharedPtr answer_timer_;
};

}  // namespace service
}  // namespace naoqi
#endif
