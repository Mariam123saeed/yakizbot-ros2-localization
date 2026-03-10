#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

/**
 * TwistRelayNode - A ROS2 node that relays Twist messages between different formats
 * 
 * This node serves as a bridge between:
 * 1. Unstamped Twist messages to Stamped Twist messages (for controller)
 * 2. Stamped Twist messages to Unstamped Twist messages (for joystick input)
 */
class TwistRelayNode : public rclcpp::Node {
public:
    /**
     * Constructor: Initializes the node and sets up all publishers and subscribers
     */
    TwistRelayNode() : Node("twist_relay")
    {
        // Subscriber for unstamped Twist commands (from teleop or navigation)
        // Listens to /yakizbot_controller/cmd_vel_unstamped topic
        controller_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/yakizbot_controller/cmd_vel_unstamped",
            10,  // Queue size
            std::bind(&TwistRelayNode::controller_twist_callback, this, std::placeholders::_1)
        );
        
        // Publisher for stamped Twist commands (for controller that requires timestamp)
        // Publishes to /yakizbot_controller/cmd_vel topic
        controller_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
            "/yakizbot_controller/cmd_vel", 10);
        
        // Subscriber for stamped Twist commands (from joystick with timestamp)
        // Listens to /input_joy/cmd_vel_stamped topic
        joy_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/input_joy/cmd_vel_stamped",
            10,
            std::bind(&TwistRelayNode::joy_twist_callback, this, std::placeholders::_1)
        );
        
        // Publisher for unstamped Twist commands (for joystick input without timestamp)
        // Publishes to /input_joy/cmd_vel topic
        joy_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
            "/input_joy/cmd_vel", 10);
    }

private:
    /**
     * Callback function for unstamped Twist messages (controller input)
     * Converts unstamped Twist to stamped Twist by adding current timestamp
     * 
     * @param msg Pointer to received unstamped Twist message
     */
    void controller_twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // Create a new stamped Twist message
        geometry_msgs::msg::TwistStamped twist_stamped;
        
        // Add current timestamp to the header
        twist_stamped.header.stamp = get_clock()->now();
        
        // Copy the twist data from the incoming message
        twist_stamped.twist = *msg;
        
        // Publish the stamped message
        controller_pub_->publish(twist_stamped);
    }

    /**
     * Callback function for stamped Twist messages (joystick input)
     * Extracts the twist data and publishes it as unstamped Twist
     * 
     * @param msg Pointer to received stamped Twist message
     */
    void joy_twist_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
    {
        // Create a new unstamped Twist message
        geometry_msgs::msg::Twist twist;
        
        // Copy only the twist data (discard the header/timestamp)
        twist = msg->twist;
        
        // Publish the unstamped message
        joy_pub_->publish(twist);
    }

    // Member variables for subscribers and publishers
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr controller_sub_;           // Subscriber for controller unstamped commands
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr controller_pub_;       // Publisher for controller stamped commands
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr joy_sub_;           // Subscriber for joystick stamped commands
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr joy_pub_;                     // Publisher for joystick unstamped commands
};

/**
 * Main function: Initializes ROS2, creates the node, and spins
 */
int main(int argc, char * argv[])
{
    // Initialize ROS2
    rclcpp::init(argc, argv);
    
    // Create an instance of the TwistRelayNode
    auto node = std::make_shared<TwistRelayNode>();
    
    // Keep the node running and processing callbacks
    rclcpp::spin(node);
    
    // Clean shutdown
    rclcpp::shutdown();
    return 0;
}