#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "yakizbot_msgs/action/fibonacci.hpp"

#include <memory>
#include <sstream>  // Added for stringstream

using namespace std::chrono_literals;
using namespace std::placeholders;


namespace yakizbot_cpp_examples
{
/**
 * This node implements a simple action client for the Fibonacci sequence calculation.
 * It demonstrates the basic structure of an action client in ROS2 including:
 * - Connecting to an action server
 * - Sending a goal
 * - Receiving goal acceptance/rejection
 * - Receiving feedback during execution
 * - Receiving the final result
 * 
 * The client requests the Fibonacci sequence up to order 10
 * and displays the sequence as it's being calculated.
 */
class SimpleActionClient : public rclcpp::Node
{
public:
  explicit SimpleActionClient(const rclcpp::NodeOptions& options)
    : Node("simple_action_client", options)
  {
    // Create an action client for the Fibonacci action
    client_ = rclcpp_action::create_client<yakizbot_msgs::action::Fibonacci>(this, "fibonacci");
    
    // Create a one-shot timer to send the goal after the node starts
    timer_ = create_wall_timer(1s, std::bind(&SimpleActionClient::timerCallback, this));
  }

private:
  rclcpp_action::Client<yakizbot_msgs::action::Fibonacci>::SharedPtr client_;  // Action client
  rclcpp::TimerBase::SharedPtr timer_;  // Timer for delayed goal sending

  /**
   * Timer callback that sends the goal to the action server.
   * This is called once when the node starts.
   */
  void timerCallback()
  {
    timer_->cancel();  // One-shot timer, cancel after first call

    // Wait for the action server to become available
    if (!client_->wait_for_action_server())
    {
      RCLCPP_ERROR(get_logger(), "Action server not available after waiting");
      rclcpp::shutdown();  // Shutdown if server not available
    }

    // Create and configure the goal
    auto goal_msg = yakizbot_msgs::action::Fibonacci::Goal();
    goal_msg.order = 10;  // Request Fibonacci sequence up to order 10

    RCLCPP_INFO(get_logger(), "Sending goal");

    // Configure callbacks for the goal
    auto send_goal_options =
        rclcpp_action::Client<yakizbot_msgs::action::Fibonacci>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        std::bind(&SimpleActionClient::goalCallback, this, _1);
    send_goal_options.feedback_callback =
        std::bind(&SimpleActionClient::feedbackCallback, this, _1, _2);
    send_goal_options.result_callback =
        std::bind(&SimpleActionClient::resultCallback, this, _1);
    
    // Send the goal asynchronously
    client_->async_send_goal(goal_msg, send_goal_options);
  }

  /**
   * Callback for when the server responds to the goal request
   * 
   * @param goal_handle Handle to the goal, nullptr if rejected
   */
  void goalCallback(const rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::SharedPtr& goal_handle)
  {
    if (!goal_handle)
    {
      RCLCPP_ERROR(get_logger(), "Goal was rejected by server");
    }
    else
    {
      RCLCPP_INFO(get_logger(), "Goal accepted by server, waiting for result");
    }
  }

  /**
   * Callback for receiving feedback from the server during goal execution
   * 
   * @param goal_handle Handle to the goal
   * @param feedback Feedback message containing partial sequence
   */
  void feedbackCallback(rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::SharedPtr,
                        const std::shared_ptr<const yakizbot_msgs::action::Fibonacci::Feedback> feedback)
  {
    std::stringstream ss;
    ss << "Next number in sequence received: ";
    for (auto number : feedback->partial_sequence)
    {
      ss << number << " ";
    }
    RCLCPP_INFO(get_logger(), ss.str().c_str());
  }

  /**
   * Callback for when the goal execution is complete
   * 
   * @param result Wrapped result containing the final sequence and status code
   */
  void resultCallback(
      const rclcpp_action::ClientGoalHandle<yakizbot_msgs::action::Fibonacci>::WrappedResult& result)
  {
    // Check the result status
    switch (result.code)
    {
      case rclcpp_action::ResultCode::SUCCEEDED:
        break;  // Success, continue to print result
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_ERROR(get_logger(), "Goal was aborted");
        return;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_ERROR(get_logger(), "Goal was canceled");
        return;
      default:
        RCLCPP_ERROR(get_logger(), "Unknown result code");
        return;
    }
    
    // Print the complete Fibonacci sequence
    std::stringstream ss;
    ss << "Result received: ";
    for (auto number : result.result->sequence)
    {
      ss << number << " ";
    }
    RCLCPP_INFO(get_logger(), ss.str().c_str());
    
    rclcpp::shutdown();  // Shutdown the node after receiving the result
  }
};
}  // namespace yakizbot_cpp_examples

// Register the node as a component for dynamic loading
RCLCPP_COMPONENTS_REGISTER_NODE(yakizbot_cpp_examples::SimpleActionClient)