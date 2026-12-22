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

#ifndef OUTPUT_VOLUME_SERVICE_HPP
#define OUTPUT_VOLUME_SERVICE_HPP

#include <mutex>
#include <optional>
#include <string>

#include <naoqi_driver/service/service.hpp>

#include <rclcpp/rclcpp.hpp>

#include <naoqi_bridge_msgs/srv/get_float.hpp>
#include <naoqi_bridge_msgs/srv/set_float.hpp>
#include <qi/session.hpp>

namespace naoqi
{
namespace service
{

/**
 * Pepper's system volume (ALAudioDevice's output volume, 0-100 %): set it
 * with SetFloat on topic, read it with GetFloat on get_topic. The volume
 * from before the first set comes back when the driver stops (restore()):
 * the robot is left as it was found.
 */
class OutputVolumeService : public Service
{
public:
  OutputVolumeService(
    const std::string & name, const std::string & topic, const std::string & get_topic,
    const qi::SessionPtr & session);

  /// Restores the volume from before the first set, if one was made.
  ~OutputVolumeService() override;

  std::string name() const override
  {
    return name_;
  }

  std::string topic() const override
  {
    return topic_;
  }

  void reset(rclcpp::Node * node) override;

  void set(
    const std::shared_ptr<naoqi_bridge_msgs::srv::SetFloat::Request> req,
    std::shared_ptr<naoqi_bridge_msgs::srv::SetFloat::Response> resp);

  void get(
    const std::shared_ptr<naoqi_bridge_msgs::srv::GetFloat::Request> req,
    std::shared_ptr<naoqi_bridge_msgs::srv::GetFloat::Response> resp);

  /// Puts back the volume from before the first set; true if it did (or
  /// there was nothing to put back).
  bool restore();

private:
  const std::string name_;
  const std::string topic_;
  const std::string get_topic_;

  const qi::SessionPtr session_;   // a copy: the driver's may go first
  std::mutex mutex_;
  std::optional<int> original_;    // the volume before the first set
  rclcpp::Service<naoqi_bridge_msgs::srv::SetFloat>::SharedPtr set_service_;
  rclcpp::Service<naoqi_bridge_msgs::srv::GetFloat>::SharedPtr get_service_;
};

}  // namespace service
}  // namespace naoqi
#endif
