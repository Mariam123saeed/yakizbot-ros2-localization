# Import necessary ROS 2 and Python launch modules
from launch import LaunchDescription                      # Used to create and return the launch description
from launch_ros.actions import Node                       # Used to define ROS 2 nodes to be launched
from launch.actions import DeclareLaunchArgument           # Allows defining input arguments for the launch file
import os                                                  # Standard Python module to handle file paths
from ament_index_python.packages import get_package_share_directory  # Finds package paths in the ROS 2 workspace
from launch_ros.parameter_descriptions import ParameterValue        # Used to define parameters dynamically
from launch.substitutions import Command, LaunchConfiguration       # Used to execute shell commands and access launch args


def generate_launch_description():
    """
    This function defines and returns a LaunchDescription object
    that describes how to launch the robot model visualization
    using the robot_state_publisher, joint_state_publisher_gui, and RViz.
    """

    # Declare an argument for the robot model file
    # The user can specify the URDF/XACRO file path when running the launch file.
    # If no path is given, it defaults to yakizbot.urdf.xacro inside the yakizbot_description package.
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(
            get_package_share_directory("yakizbot_description"),  # Get the path to the package
            "urdf",                                              # Go to the urdf folder
            "yakizbot.urdf.xacro"                                # Default robot model file
        ),
        description="Absolute path to robot URDF file"            # Description shown in CLI help
    )

    # Convert the XACRO file into a URDF string at runtime using the 'xacro' command.
    # This ensures that any macros or parameters in the XACRO are processed before loading.
    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("model")]),  # Run: xacro <model file path>
        value_type=str                                     # Store result as a string
    )

    # Define the robot_state_publisher node
    # This node publishes the robot's state (joint positions, etc.)
    # so that RViz or other nodes can visualize and use the robot model.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}]  # Pass the processed URDF to the node
    )

    # Define the joint_state_publisher_gui node
    # This node opens a GUI window that lets the user move the robot's joints manually.
    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui"
    )

    # Define the RViz2 node to visualize the robot
    # Loads a predefined RViz configuration file for display.
    rviz_node = Node(
        package="rviz2",                      # Package containing RViz2
        executable="rviz2",                   # The executable to run
        name="rviz2",                         # Node name
        output="screen",                      # Print output to the terminal
        arguments=[
            "-d",                             # Load a specific RViz configuration file
            os.path.join(
                get_package_share_directory("yakizbot_description"),
                "rviz",
                "display.rviz"                # Custom RViz configuration file
            ),
        ],
    )

    # Return a LaunchDescription that includes all defined actions (nodes + arguments)
    return LaunchDescription([
        model_arg,                     # Launch argument for model path
        robot_state_publisher,         # Publishes robot transforms
        joint_state_publisher_gui_node,# GUI for joint control
        rviz_node,                     # Visualization in RViz
    ])
