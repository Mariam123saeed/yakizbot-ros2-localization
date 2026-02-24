# Import standard Python libraries and ROS 2 launch tools
import os
from os import pathsep
from pathlib import Path
from ament_index_python.packages import get_package_share_directory  # To locate package directories in the workspace
from launch import LaunchDescription                                 # The core class used to describe what to launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression     # For executing shell commands and using arguments
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node                                   # Used to define ROS 2 nodes
from launch_ros.parameter_descriptions import ParameterValue          # For dynamic parameter configuration


def generate_launch_description():
   
    """
    Launch file for spawning the YakizBot robot into Gazebo (Ignition or Gazebo Garden)
    and setting up the necessary ROS 2 bridge and state publisher.
    """

    # Get the path to the yakizbot_description package
    # This allows us to locate the URDF/XACRO files and other resources inside the package
    yakizbot_description = get_package_share_directory("yakizbot_description")
    
    # Declare a launch argument for the model path
    # This lets the user specify which robot model (URDF/XACRO) to load when launching.
    # If not provided, it defaults to yakizbot.urdf.xacro.
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(
            yakizbot_description, "urdf", "yakizbot.urdf.xacro"
        ),
        description="Absolute path to robot urdf file"
    )

    world_name_arg =DeclareLaunchArgument (name="world_name",default_value="empty")

    world_path = PathJoinSubstitution([
        yakizbot_description,
        "worlds",
        PythonExpression(expression=["'",LaunchConfiguration("world_name"), "'","+ '.world'"])
    ])
    
    model_path =  str(Path(yakizbot_description).parent.resolve())
    model_path += pathsep + os.path.join(yakizbot_description, "models")
        

    # Set an environment variable for Gazebo
    # The GZ_SIM_RESOURCE_PATH tells Gazebo where to look for models, meshes, and other resources.
    # Here, we include the parent directory of the yakizbot_description package.
    gazebo_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", model_path        
    )

    ros_distro = os.environ["ROS_DISTRO"]
    is_ignition = "True" if ros_distro == "humble" else "False"


    # Convert the XACRO file to URDF dynamically using the 'xacro' command at runtime.
    # This ensures that all macros and parameters are processed before sending to robot_state_publisher.
    robot_description = ParameterValue(
    Command([
        "xacro ",
        LaunchConfiguration("model"),
        " ",
        "is_ignition:=",
        is_ignition
    ]),
    value_type=str
)


    # Define the robot_state_publisher node
    # Publishes the transforms (TF) between the robot’s links based on the URDF description.
    # The "use_sim_time" parameter is set to True to synchronize simulation time from Gazebo.
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }]
    )

    # Include the default Gazebo simulation launch file (from the ros2_gz_sim package)
    # This starts the Gazebo simulator with an empty world (-r empty.sdf) and verbose output (-v 4).
    gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"  ]),
            launch_arguments={
                   "gz_args": PythonExpression (["'", world_path, " -v 4 -r'"])  # Verbosity level 4, run simulation with empty world
            }.items()
        )

    # Spawn the YakizBot robot model inside Gazebo
    # It listens to the 'robot_description' topic published by robot_state_publisher and creates the model.
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "yakizbot"],  # Name of robot inside Gazebo
    )

    # Bridge between ROS 2 and Gazebo topics
    # The parameter_bridge node translates messages between Gazebo and ROS 2 ecosystems.
    # Here, we bridge the simulation clock so ROS nodes can stay synchronized with Gazebo time.
    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock]",  # Bridge Gazebo clock topic
        ]
    )

    # Return a LaunchDescription containing all defined actions (nodes, env vars, and launch args)
    return LaunchDescription([
        model_arg,                   # Model file path argument
        world_name_arg,
        gazebo_resource_path,        # Add package path to Gazebo’s resource search path
        robot_state_publisher_node,  # Publish robot TF transforms
        gazebo,                      # Launch Gazebo simulator
        gz_spawn_entity,             # Spawn YakizBot model
        gz_ros2_bridge,              # Bridge simulation time between ROS 2 and Gazebo
    ])
