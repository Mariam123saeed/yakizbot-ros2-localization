#include <string>
#include <memory>
#include <chrono>
#include <thread>
#include <math.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "twist_mux_msgs/action/joy_turbo.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

/**
 * This node implements a safety stop system for the yakizbot robot.
 * It monitors laser scan data and defines three safety zones:
 * - FREE: No obstacles within warning distance
 * - WARNING: Obstacle within warning distance (slow down)
 * - DANGER: Obstacle within danger distance (emergency stop)
 * 
 * The node publishes safety stop signals, visualizes the safety zones,
 * and controls robot speed through action servers.
 */

enum State{
  FREE = 0,      // Safe zone - no obstacles detected
  WARNING,        // Warning zone - obstacle detected within warning distance
  DANGER          // Danger zone - obstacle detected within danger distance (emergency stop)
};

class SafetyStop : public rclcpp::Node
{
public:
  SafetyStop() : Node("safety_stop_node"), is_first_msg_(true), state_{State::FREE}, prev_state_{State::FREE}
  {
    // Declare and load configuration parameters
    declare_parameter<double>("warning_distance", 0.6);      // Warning zone radius in meters
    declare_parameter<double>("danger_distance", 0.2);       // Danger zone radius in meters
    declare_parameter<std::string>("scan_topic", "scan");     // Laser scan topic name
    declare_parameter<std::string>("safety_stop_topic", "safety_stop");  // Safety stop output topic
    warning_distance_ = get_parameter("warning_distance").as_double();
    danger_distance_ = get_parameter("danger_distance").as_double();
    std::string scan_topic = get_parameter("scan_topic").as_string();
    std::string safety_stop_topic = get_parameter("safety_stop_topic").as_string();

    // Initialize subscribers and publishers
    laser_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, 10, std::bind(&SafetyStop::laserCallback, this, _1));
    safety_stop_pub_ = create_publisher<std_msgs::msg::Bool>(safety_stop_topic, 10);
    zones_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("zones", 10);
    
    // Initialize action clients for speed control
    decrease_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(this, "joy_turbo_decrease");
    increase_speed_client_ = rclcpp_action::create_client<twist_mux_msgs::action::JoyTurbo>(this, "joy_turbo_increase");
    
    // Wait for action servers to become available
    while(!decrease_speed_client_->wait_for_action_server(1s) && rclcpp::ok())
    {
      RCLCPP_WARN(get_logger(), "Action /joy_turbo_decrease not available! Waiting..");
      std::this_thread::sleep_for(2s);
    }
    while(!increase_speed_client_->wait_for_action_server(1s) && rclcpp::ok())
    {
      RCLCPP_WARN(get_logger(), "Action /joy_turbo_increase not available! Waiting..");
      std::this_thread::sleep_for(2s);
    }

    // Prepare visualization markers for safety zones
    visualization_msgs::msg::Marker warning_zone;
    warning_zone.id = 0;
    warning_zone.type = visualization_msgs::msg::Marker::CYLINDER;  // Cylinder shape for zones
    warning_zone.action = visualization_msgs::msg::Marker::ADD;
    warning_zone.scale.z = 0.001;  // Very flat cylinder (like a disk)
    warning_zone.scale.x = warning_distance_ * 2;  // Diameter = 2 * radius
    warning_zone.scale.y = warning_distance_ * 2;
    warning_zone.color.r = 1.0;     // Yellow color for warning zone
    warning_zone.color.g = 0.984;
    warning_zone.color.b = 0.0;
    warning_zone.color.a = 0.5;      // Semi-transparent
    zones_.markers.push_back(warning_zone);
    
    // Danger zone (red, slightly elevated to show on top)
    visualization_msgs::msg::Marker danger_zone = warning_zone;
    danger_zone.id = 1;
    danger_zone.scale.x = danger_distance_ * 2;
    danger_zone.scale.y = danger_distance_ * 2;
    danger_zone.color.r = 1.0;       // Red color for danger zone
    danger_zone.color.g = 0.0;
    danger_zone.color.b = 0.0;
    danger_zone.color.a = 0.5;
    danger_zone.pose.position.z = 0.001;  // Slightly above warning zone to avoid z-fighting
    zones_.markers.push_back(danger_zone);
  }

private:
  double warning_distance_, danger_distance_;  // Zone radii
  bool is_first_msg_;                           // Flag for first laser message
  State state_, prev_state_;                     // Current and previous safety states
  visualization_msgs::msg::MarkerArray zones_;   // Visualization markers
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr safety_stop_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr zones_pub_;
  rclcpp_action::Client<twist_mux_msgs::action::JoyTurbo>::SharedPtr decrease_speed_client_;
  rclcpp_action::Client<twist_mux_msgs::action::JoyTurbo>::SharedPtr increase_speed_client_;

  /**
   * Callback function for laser scan messages.
   * Analyzes distance measurements and updates safety state accordingly.
   * Controls robot speed and publishes safety stop signals based on state changes.
   * 
   * @param msg Laser scan message containing distance measurements
   */
  void laserCallback(const sensor_msgs::msg::LaserScan &msg)
  {
    // Analyze laser ranges to determine safety state
    state_ = State::FREE;
    for (const auto &range : msg.ranges)
    {
      if (!std::isinf(range) && range <= warning_distance_)
      {
        state_ = State::WARNING;
        
        if (range <= danger_distance_)
        {
          state_ = State::DANGER;
          // Emergency stop - break immediately
          break;
        }
      }
    }

    // Handle state transitions
    if(state_ != prev_state_)
    {
      std_msgs::msg::Bool is_safety_stop;
      if(state_ == State::WARNING)
      {
        // Warning state: slow down, highlight warning zone
        is_safety_stop.data = false;
        decrease_speed_client_->async_send_goal(twist_mux_msgs::action::JoyTurbo::Goal());
        zones_.markers.at(0).color.a = 1.0;  // Make warning zone fully opaque
        zones_.markers.at(1).color.a = 0.5;  // Keep danger zone semi-transparent
      }
      else if(state_ == State::DANGER)
      {
        // Danger state: emergency stop, highlight both zones
        is_safety_stop.data = true;
        zones_.markers.at(0).color.a = 1.0;  // Full opacity for warning zone
        zones_.markers.at(1).color.a = 1.0;  // Full opacity for danger zone
      }
      else if(state_ == State::FREE)
      {
        // Free state: resume normal speed, dim both zones
        is_safety_stop.data = false;
        increase_speed_client_->async_send_goal(twist_mux_msgs::action::JoyTurbo::Goal());
        zones_.markers.at(0).color.a = 0.5;  // Semi-transparent warning zone
        zones_.markers.at(1).color.a = 0.5;  // Semi-transparent danger zone
      }

      prev_state_ = state_;
      safety_stop_pub_->publish(is_safety_stop);
    }

    // Set frame_id for visualization markers on first message
    if(is_first_msg_)
    {
      for(auto & zone : zones_.markers)
      {
        zone.header.frame_id = msg.header.frame_id;  // Use laser frame for visualization
      }
      is_first_msg_ = false;
    }
    zones_pub_->publish(zones_);
  }
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyStop>());
  rclcpp::shutdown();
  return 0;
}