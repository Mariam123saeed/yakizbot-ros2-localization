#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "yakizbot_msgs/action/fibonacci.hpp"


#include <memory>
#include <thread>


using namespace std::placeholders;

namespace yakizbot_cpp_examples
{
/**
 * This node implements a simple action server for the Fibonacci sequence calculation.
 * It demonstrates the basic structure of an action server in ROS2 including:
 * - Goal handling (accept/reject)
 * - Cancel handling
 * - Goal execution with feedback
 * - Result generation
 * 
 * The server calculates the Fibonacci sequence up to a specified order
 * and provides feedback after each step.
 */
class SimpleActionServer : public rclcpp::Node
{
public:
  explicit SimpleActionServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("simple_action_server", options)
  {
    RCLCPP_INFO(get_logger(), "Starting the Server");
    
    // Create an action server for the Fibonacci action
    action_server_ = rclcpp_action::create_server<yakizbot_msgs::action::Fibonacci>(
        this, 
        "fibonacci",                                      // Action name
        std::bind(&SimpleActionServer::goalCallback, this, _1, _2),     // Goal callback
        std::bind(&SimpleActionServer::cancelCallback, this, _1),       // Cancel callback
        std::bind(&SimpleActionServer::acceptedCallback, this, _1));    // Accepted callback
  }

private:
  rclcpp_action::Server<yakizbot_msgs::action::Fibonacci>::SharedPtr action_server_;

  /**
   * Callback for handling new goal requests from clients
   * 
   * @param uuid Unique identifier for the goal
   * @param goal The goal request containing the Fibonacci order
   * @return Response indicating whether to accept or reject the goal
   */
  rclcpp_action::GoalResponse goalCallback(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const yakizbot_msgs::action::Fibonacci::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Received goal request with order %d", goal->order);
    (void)uuid;  // Unused parameter
    // Accept all goals and execute them immediately
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  /**
   * Callback for handling cancel requests from clients
   * 
   * @param goal_handle Handle to the goal being cancelled
   * @return Response indicating whether the cancel request is accepted
   */
  rclcpp_action::CancelResponse cancelCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    (void)goal_handle;  // Unused parameter
    // Accept all cancel requests
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  /**
   * Callback for when a goal has been accepted for execution
   * This runs in the executor thread, so we need to spin up a new thread
   * for the actual execution to avoid blocking
   * 
   * @param goal_handle Handle to the accepted goal
   */
  void acceptedCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
  {
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{ std::bind(&SimpleActionServer::execute, this, _1), goal_handle }.detach();
  }

  /**
   * Main execution function that calculates the Fibonacci sequence
   * Runs in a separate thread to not block the executor
   * 
   * @param goal_handle Handle to the goal being executed
   */
  void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<yakizbot_msgs::action::Fibonacci>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Executing goal");
    rclcpp::Rate loop_rate(1);  // 1 Hz loop rate for demonstration
    
    const auto goal = goal_handle->get_goal();  // Get the goal (Fibonacci order)
    auto feedback = std::make_shared<yakizbot_msgs::action::Fibonacci::Feedback>();
    auto& sequence = feedback->partial_sequence;  // Reference to the feedback sequence
    sequence.push_back(0);  // Fibonacci starts with 0
    sequence.push_back(1);  // Then 1
    auto result = std::make_shared<yakizbot_msgs::action::Fibonacci::Result>();

    // Calculate Fibonacci sequence up to the requested order
    for (int i = 1; (i < goal->order) && rclcpp::ok(); ++i)
    {
      // Check if there is a cancel request from the client
      if (goal_handle->is_canceling())
      {
        result->sequence = sequence;
        goal_handle->canceled(result);  // Mark the goal as canceled and send result
        RCLCPP_INFO(get_logger(), "Goal canceled");
        return;
      }
      
      // Update sequence with next Fibonacci number
      sequence.push_back(sequence[i] + sequence[i - 1]);
      
      // Publish feedback to the client
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(get_logger(), "Publish feedback");

      loop_rate.sleep();  // Wait for 1 second before next iteration
    }

    // Check if goal is done and node is still running
    if (rclcpp::ok())
    {
      result->sequence = sequence;
      goal_handle->succeed(result);  // Mark the goal as successful and send result
      RCLCPP_INFO(get_logger(), "Goal succeeded");
    }
  }
};
}  // namespace yakizbot_cpp_examples

// Register the node as a component for dynamic loading
RCLCPP_COMPONENTS_REGISTER_NODE(yakizbot_cpp_examples::SimpleActionServer)