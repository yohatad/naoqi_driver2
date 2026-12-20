#include <memory>

#include "actions/goal_worker.hpp"
#include <rclcpp_action/rclcpp_action.hpp>
#include <qi/session.hpp>
#include <naoqi_bridge_msgs/action/run_led.hpp>

namespace naoqi
{
namespace action
{

/**
 * The LED action server. Goals on different targets run together; a goal on a target
 * that already has one running is rejected. Destroying the handle stops the running goals.
 */
std::unique_ptr<ActionHandle>
createRunLedServer(rclcpp::Node * node, qi::SessionPtr session);

}  // namespace action
}  // namespace naoqi
