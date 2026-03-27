# Section 9 – Localization with Known Map

> **Course Source**: This content is based on Section 9 of the Udemy course  
> **"Self-Driving and ROS 2: Learn by Doing - Map & Localization"**  
> [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)

## Table of Contents

### Part 1: Theoretical Foundations
1. [Localization with Known Map](#1-localization-with-known-map)
2. [Map-based Localization](#2-map-based-localization)
3. [Single and Multiple Hypothesis Localization](#3-single-and-multiple-hypothesis-localization)
4. [Markov Localization](#4-markov-localization)
5. [Randomized Sampling](#5-randomized-sampling)
6. [Monte Carlo Localization](#6-monte-carlo-localization)
7. [Nav2 AMCL](#7-nav2-amcl)

### Part 2: Laboratory Work
8. [Lab 1: Setting Up Nav2 AMCL](#8-lab-1-setting-up-nav2-amcl)
9. [Lab 2: Testing Nav2 AMCL](#9-lab-2-testing-nav2-amcl)

---

# Part 1: Theoretical Foundations

## 1. Localization with Known Map

### 1.1 The Problem Formulation

In the previous section, we addressed the **mapping with known poses** problem, where our goal was to find the map **m** of the environment using lidar readings, odometry measurements, and robot positions.

Now that we have a map (an occupancy grid of the environment), how can we use it to improve the robot's localization and correct all those inevitable odometry errors?

The problem we want to solve in this section is called **localization with a known map**.

![Localization with Known Map](sec9/LocalizationWithKnownMap.png)

### 1.2 What We Know

In this problem, we assume:

| Component | Description |
|-----------|-------------|
| **Map (m)** | We know what the surrounding world looks like (e.g., through an occupancy grid) |
| **Odometry (uₜ)** | Noisy but we have it |
| **Sensor Readings (zₜ)** | Noisy lidar readings of the environment |

### 1.3 What We Want to Find

We aim to accurately estimate the robot's position on the map over time – specifically, to estimate the variable **xₜ** at each moment.

In this section, we will see how to solve the **localization with known map** problem and how, using a map of the environment, we can correct the odometry errors that accumulate over time.

---

## 2. Map-based Localization

### 2.1 Three Essential Tools

Map-based robot localization uses three elementary tools that we have already mastered:

| Tool | Purpose |
|------|---------|
| **Odometry Motion Model** | Provides a set of possible robot positions, accounting for odometry errors |
| **Sensor Model** | Based on sensor readings, determines which areas are free/occupied |
| **Map** | The environment where we want to localize our robot |

![Map-based Localization](sec9/MapBasedLocalization1.png)

### 2.2 The General Approach

We cannot rely uniquely on odometry – these calculations are affected by measurement errors that propagate over time. To keep uncertainty small and prevent it from growing uncontrollably, we use sensors (2D LiDAR) and a map of the environment.

### 2.3 Three Phases of Localization

Sensor-based map localization consists of three phases:

#### Phase 1: Initial Guess (Prior)
We need an initial estimate of the robot's position. It doesn't need to be exact – represented as a probability distribution (Gaussian) indicating where the robot is likely to be.

#### Phase 2: State Prediction
After receiving odometry measurement **uₜ**, we calculate the new robot position. Since odometry has errors, the new estimate will be more uncertain (wider Gaussian) than the initial guess.

#### Phase 3: Measurement Update
Using a map of the environment, we compare sensor readings with known obstacles to improve localization accuracy.

![Map-based Localization Process](sec9/MapBasedLcalization2.png)

### 2.4 Combining Information

After the measurement update step, we face a conflict:
- **Odometry motion model** estimates robot position at **x₂** with one probability distribution
- **Laser model** estimates robot position at **x₂'** with another probability distribution

This conflict is resolved by **combining** the two probability distributions (multiplying the Gaussians) to obtain a new, more accurate estimate. The resulting Gaussian is taller and narrower (less uncertainty) because we combined two sources of information.

### 2.5 Recursive Nature

This algorithm is **recursive** – the three phases are continuously repeated:
1. Use previous estimate as initial guess for next iteration
2. Perform state prediction using odometry
3. Perform measurement update using lidar and map
4. Combine to get new estimate
5. Repeat

---

## 3. Single and Multiple Hypothesis Localization

### 3.1 Single Hypothesis Localization

This approach maintains **only one probability distribution** (Gaussian) to indicate the robot's current position.

**Advantage:**
- No ambiguities – robot always knows its position on the map
- Facilitates decision making

**Disadvantage:**
- Not certain that this single estimate is correct
- Very difficult to localize without errors using only one hypothesis

![Single Hypothesis](sec9/SingleHypothesis.png)

### 3.2 Multiple Hypothesis Localization

A much more robust approach involves using **multiple hypotheses**. The robot tracks its movement relative to an infinite set of possible positions.

**How it works:**
- Robot maintains a representation of several possible positions
- Same localization steps applied to each hypothesis
- All hypotheses are updated using odometry feedback
- All hypotheses are corrected using lidar information compared to the map

**Mathematically:** All hypotheses are represented as Gaussian distributions, each representing a possible robot position and its associated uncertainty.

![Multiple Hypothesis](sec9/MultipleHypothesis.png)

---

## 4. Markov Localization

### 4.1 What is Markov Localization?

Markov localization enables map-based robot localization starting from **any initial pose** – even from an unknown initial position. We don't need to provide an initial guess or starting position.

Markov localization assigns a **probability to each possible position** of the robot on the map. In the case of an occupancy grid, this means assigning a probability to each cell.

![Markov Localization](sec9/MarkovLOcalizationRepresentation.png)

### 4.2 How It Works – Mono-dimensional Example

Consider a robot limited to moving along the x-axis, equipped with a sensor that detects trees in the environment.

#### Step 1: Initialization
Markov localization starts by assigning a probability to every possible position on the map. With no prior information, it assigns the **same probability** to each possible position, resulting in a **uniform probability distribution**.

#### Step 2: Measurement Update (First Sensor Reading)
When the sensor detects a tree near the robot, all positions near a tree become more likely. All other areas have very small (but non-zero) probability, making the algorithm robust to potential sensor errors.

![Markov Localization Measurement Update](sec9/MarkovLocalization1.png)

#### Step 3: State Prediction (Robot Moves)
When the robot moves and odometry estimates the motion, the probability distributions are **translated** according to the movement. Since odometry introduces error, the new Gaussians become wider (more uncertainty).

#### Step 4: Measurement Update (Second Sensor Reading)
When the robot receives new sensor readings (e.g., detecting two trees close together), this information is used to update the probability distribution. The result is a much clearer, taller, and narrower Gaussian distribution – indicating we are more sure about the robot's position.

![Markov Localization Prediction](sec9/MarkovLocalization2.png)

### 4.3 Key Insight

We never assume we know the robot's position exactly. We continue to maintain other hypotheses (though with very small probability) in case future sensor readings might be wrong. As the robot moves, the probability distribution shifts according to odometry, and new sensor readings refine it.

---

## 5. Randomized Sampling

### 5.1 The Computational Cost Problem

Markov localization is elegant and solves the global localization problem without needing prior information about the robot's initial position. However, it comes at a **computational cost**.

**Example: 2D Map (10m × 10m, 10cm resolution)**
- Cells needed: 100 × 100 = **10,000 possible positions**

**Adding Orientation (θ) with 1° resolution**
- 360 possible orientations
- Total hypotheses: 10,000 × 360 = **3,600,000 hypotheses**

This number grows exponentially with larger maps or 3D environments (e.g., drones). We simply cannot keep track of all possible poses.

### 5.2 The Solution: Sampling

We must settle for a **subset** – a sampling of all possible poses. But how do we choose which poses to track?

Since there's no logical reason to discard one pose over another, the approach is **random**. Randomized sampling algorithms extract a subset of all possible positions and apply Markov localization steps only to track this subset.

**Trade-off:**
- Less computationally expensive
- **Violates completeness** – some poses are discarded (probability = 0)
- Risk: due to incorrect sensor readings and discarded particles, the robot can get lost

![Randomized Sampling](sec9/RandomizedSampling.png)

---

## 6. Monte Carlo Localization

### 6.1 What is Monte Carlo Localization?

**Monte Carlo Localization** (MCL) is one of the most widely used algorithms for global localization of autonomous robots. It uses randomized sampling techniques to enhance efficiency and speed.

It is based on the same principles as Markov localization but only considers a **sampled subset** of all possible poses. It's also known as **Particle Filter**.

![Monte Carlo vs Markov](sec9/MonteCarlovsMarkov.png)

### 6.2 The Particle Concept

Each **particle** is a tiny simulation of the robot. Since we don't know exactly where the robot is, we try various hypotheses.

Each particle answers: **"What if the robot was at this point? Would the sensor reading make sense?"**

**Each particle has:**
- A **pose** (x, y, θ)
- A **weight** – indicates how likely it is that this particle represents the robot's true position based on sensor readings

### 6.3 How It Works – Three Steps

#### Step 1: Initialization (Initial Guess)

We provide an approximate initial pose area where the robot is located.

![Monte Carlo Initialization](sec9/MonteCarlo1.png)

#### Step 2: Measurement Update (Assign Weights)

For each particle, we compare the sensor readings with the map of the environment and assign a **weight** based on how well they match.

- If the laser reading matches the map → higher weight (more likely)
- If the laser reading doesn't match → lower weight (less likely)

![Monte Carlo Measurement Update](sec9/MonteCarlo3.png)

#### Step 3: State Prediction (Move Particles)

As the robot moves, each particle is independently translated and rotated according to the odometry motion model (accounting for noise).

![Monte Carlo State Prediction](sec9/MonteCarlo4.png)

### 6.4 Resampling – Natural Selection

In the **resampling** phase:
- **Smaller particles** (low weight) are removed – they are unlikely to represent the robot's true position
- **Larger particles** (high weight) survive – they are more likely to be correct
- New particles are randomly drawn around the most likely positions to maintain the same number of particles

![Monte Carlo Resampling](sec9/MonteCarlo5.png)

### 6.5 Convergence

By iterating these three steps (measurement update → state prediction → resampling), after several iterations:
- Low-weight particles are eliminated
- Particles converge and become very close to each other
- All particles agree on the estimation of the robot's position and orientation
- The global localization problem is solved

---

## 7. Nav2 AMCL

### 7.1 What is AMCL?

**AMCL** (Adaptive Monte Carlo Localization) is a ready-to-use implementation of the Monte Carlo localization algorithm within the Nav2 package. It is perfectly integrated with ROS2 and other Nav2 tools like the Map Server.

### 7.2 Inputs and Outputs

| Input | Description |
|-------|-------------|
| **Lidar readings** | Sensor data from the environment |
| **Static Map** | Occupancy grid of the environment |
| **Robot Odometry** | Wheel encoder data |

| Output | Description |
|--------|-------------|
| **Robot Position** | Pose estimate on the map |
| **TF Transform** | Transformation between `map` and `odom` frames |

![Nav2 AMCL](sec9/Nav2AMCL.png)

### 7.3 Why Study the Theory?

Given that Nav2 AMCL already solves the global localization problem, why did we study the theory and develop these components manually?

> **"Learn by doing" – to truly understand a concept, we need to get our hands dirty.**

AMCL offers various configuration parameters for different robots and environments. To use it effectively and fine-tune it for your application, you need to **understand the theory** behind each parameter.

### 7.4 Key Parameters

| Category | Parameters | Description |
|----------|------------|-------------|
| **Odometry Motion Model** | `alpha1`, `alpha2`, `alpha3`, `alpha4` | Noise parameters for motion components |
| **Robot Model** | `robot_model_type` | `DifferentialMotionModel` or `OmniMotionModel` |
| **Sensor Model** | `laser_model_type`, `z_hit`, `z_rand`, `sigma_hit` | Laser measurement noise parameters |
| **Resampling** | `max_particles`, `min_particles`, `resample_interval` | Particle filter settings |
| **Recovery** | `recovery_alpha_fast`, `recovery_alpha_slow` | Random particle generation when lost |

![AMCL Parameters](sec9/AMCLexample.png)

---

# Part 2: Laboratory Work

## 8. Lab 1: Setting Up Nav2 AMCL

### 8.1 Update Global Localization Launch File

Modify `global_localization.launch.py` in `yakizbot_localization/launch`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Declare arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )
    
    declare_map_name = DeclareLaunchArgument(
        'map_name',
        default_value='small_house',
        description='Name of the map to load'
    )
    
    declare_amcl_config = DeclareLaunchArgument(
        'amcl_config',
        default_value=os.path.join(
            get_package_share_directory('yakizbot_localization'),
            'config',
            'amcl.yaml'
        ),
        description='AMCL configuration file'
    )
    
    # Get runtime values
    map_name = LaunchConfiguration('map_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    amcl_config = LaunchConfiguration('amcl_config')
    
    # Build map path
    map_path = PathJoinSubstitution([
        get_package_share_directory('yakizbot_mapping'),
        'maps',
        map_name,
        'map.yaml'
    ])
    
    # Map server node
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_path,
            'use_sim_time': use_sim_time
        }]
    )
    
    # AMCL node
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            amcl_config,
            {'use_sim_time': use_sim_time}
        ]
    )
    
    # List of lifecycle nodes to manage
    lifecycle_nodes = ['map_server', 'amcl']
    
    # Lifecycle manager node
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'node_names': lifecycle_nodes,
            'use_sim_time': use_sim_time,
            'autostart': True
        }]
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_map_name,
        declare_amcl_config,
        map_server,
        amcl,
        lifecycle_manager
    ])
```

### 8.2 Create AMCL Configuration File

Create `config/amcl.yaml` in `yakizbot_localization`:

```yaml
amcl:
  ros__parameters:
    # Node interface parameters
    use_sim_time: true
    base_frame_id: "base_footprint"
    global_frame_id: "map"
    odom_frame_id: "odom"
    scan_topic: "scan"
    map_topic: "map"
    tf_broadcast: true
    transform_tolerance: 1.0
    save_pose_rate: 0.5
    
    # Initial pose
    set_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0
    
    # Odometry motion model parameters
    robot_model_type: "nav2_amcl::DifferentialMotionModel"
    alpha1: 0.2
    alpha2: 0.2
    alpha3: 0.2
    alpha4: 0.2
    
    # Sensor model parameters
    laser_model_type: "likelihood_field"
    max_beams: 60
    laser_min_range: -1.0
    laser_max_range: 100.0
    laser_likelihood_max_dist: 2.0
    
    # Measurement model weights
    z_hit: 0.5
    z_short: 0.05
    z_max: 0.05
    z_rand: 0.5
    sigma_hit: 0.2
    lambda_short: 0.1
    
    # Beam skipping (disabled by default)
    do_beamskip: false
    beam_skip_distance: 0.5
    beam_skip_threshold: 0.3
    beam_skip_error_threshold: 0.9
    
    # Particle filter parameters
    max_particles: 2000
    min_particles: 500
    resample_interval: 1
    pf_err: 0.05
    pf_z: 0.99
    
    # Recovery parameters (disabled by default)
    recovery_alpha_fast: 0.0
    recovery_alpha_slow: 0.0
    
    # Update thresholds
    update_min_d: 0.25
    update_min_a: 0.2
```

### 8.3 Update package.xml

```xml
<exec_depend>nav2_amcl</exec_depend>
```

### 8.4 Build and Install

```bash
cd ~/yakizbot_ws
colcon build
```

---

## 9. Lab 2: Testing Nav2 AMCL

### 9.1 Launch the Simulation

```bash
# Terminal 1
ros2 launch yakizbot_bringup simulated_robot.launch.py world_name:=small_house
```

![Lab 1 - Gazebo Small House](sec9/lab1.png)

### 9.2 Start Global Localization

```bash
# Terminal 2
ros2 launch yakizbot_localization global_localization.launch.py
```

### 9.3 Install RViz Plugin

```bash
# Terminal 3
sudo apt install ros-humble-nav2-rviz-plugins
```

### 9.4 Visualize in RViz

```bash
# Terminal 4
rviz2
```

**RViz Configuration:**

1. Set Fixed Frame to `map`
2. Add TF display
3. Add Map display (topic: `/map`) – change durability to `Transient Local`
4. Add LaserScan display (topic: `/scan`)
5. Add ParticleCloud display (topic: `/particle_cloud`) – set reliability to `Best Effort`

![Lab 2 - RViz Particle Cloud](sec9/lab1_2.png)

### 9.5 Controlling the Robot Without a Joystick

If you don't have a joystick, you can control the robot directly from the terminal using `ros2 topic pub` commands.

#### Basic Command – Move Forward

```bash
ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
"linear:
  x: 1.0
angular:
  z: 0.0"
```

| Command Part | Meaning |
|--------------|---------|
| `ros2 topic pub` | Publish a message to a topic |
| `/yakizbot_controller/cmd_vel_unstamped` | Topic that controls robot movement |
| `geometry_msgs/msg/Twist` | Message type (contains linear and angular velocities) |
| `linear: x: 1.0` | Forward linear speed (1 meter/second) |
| `angular: z: 0.0` | Angular speed (0 means no rotation) |

#### Movement Examples

| Action | Command |
|--------|---------|
| **Move Forward** | `linear: x: 1.0` `angular: z: 0.0` |
| **Move Backward** | `linear: x: -1.0` `angular: z: 0.0` |
| **Rotate Left** | `linear: x: 0.0` `angular: z: 1.0` |
| **Rotate Right** | `linear: x: 0.0` `angular: z: -1.0` |
| **Move Forward with Turn** | `linear: x: 0.5` `angular: z: 0.5` |

#### Example: Rotate Left

```bash
ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
"linear:
  x: 0.0
angular:
  z: 1.0"
```

#### Continuous Publishing

To keep the robot moving continuously (e.g., at 10 Hz):

```bash
ros2 topic pub --rate 10 /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
"linear:
  x: 1.0
angular:
  z: 0.0"
```

#### Stop the Robot

```bash
ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist \
"linear:
  x: 0.0
angular:
  z: 0.0"
```

#### Tips

- Start with low speeds (0.2 – 0.5 m/s) to maintain control, especially in tight environments like the small house
- Use `--once` (default) for single movement commands, or `--rate <hz>` for continuous movement
- The robot will only move while you're publishing – stop publishing to stop the robot

---

### 9.6 Provide Initial Pose

Use the **2D Pose Estimate** tool in RViz to click where the robot is located.

![Lab 3 - Setting Initial Pose](sec9/lab1_3.png)

### 9.7 Observe Particle Convergence

As the robot moves (using joystick or terminal commands):

- Particles initially spread around the initial estimate
- As the robot moves, particles start to converge
- The particle cloud becomes denser around the true robot position
- Laser scan matches the map features

![Lab 4 - Particle Convergence](sec9/lab1_4.png)

### 9.8 Test with Wrong Initial Pose

Give a completely wrong initial pose estimate (e.g., click in the living room when robot is in the kitchen).

![Lab 5 - Wrong Initial Pose](sec9/lab1_5.png)

Observe:
- Laser scan does not match the map
- Particles are spread widely
- As the robot moves, AMCL gradually relocalizes
- After enough movement, particles converge to the correct position

### 9.9 Test Recovery Parameters

Enable recovery by modifying `amcl.yaml`:

```yaml
recovery_alpha_fast: 0.1
recovery_alpha_slow: 0.001
```

Rebuild and restart:

```bash
cd ~/yakizbot_ws
colcon build
ros2 launch yakizbot_localization global_localization.launch.py
```

Give a completely wrong initial pose. AMCL will:
- Periodically generate random particles in different areas of the map
- Eventually, some particles will be generated near the robot's true position
- Those particles will gain high weight and cause convergence

### 9.10 Test Different Particle Counts

Modify `amcl.yaml`:

```yaml
max_particles: 8000
min_particles: 2000
```

Restart and observe:
- More particles means slower computation but potentially better coverage
- Particle cloud appears denser
- Convergence may be smoother

### 9.11 Summary of Commands for Robot Control

| Purpose | Command |
|---------|---------|
| **Move forward** | `ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "linear: {x: 1.0}"` |
| **Move backward** | `ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "linear: {x: -1.0}"` |
| **Rotate left** | `ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "angular: {z: 1.0}"` |
| **Rotate right** | `ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "angular: {z: -1.0}"` |
| **Stop** | `ros2 topic pub /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "linear: {x: 0.0} angular: {z: 0.0}"` |
| **Continuous forward** | `ros2 topic pub --rate 10 /yakizbot_controller/cmd_vel_unstamped geometry_msgs/msg/Twist "linear: {x: 0.5}"` |

---

## Summary

| Concept | Key Point |
|---------|-----------|
| **Localization with Known Map** | Use map to correct odometry errors |
| **Map-based Localization** | Three phases: initial guess, state prediction, measurement update |
| **Single Hypothesis** | One Gaussian – simple but not robust |
| **Multiple Hypothesis** | Multiple Gaussians – more robust |
| **Markov Localization** | Assigns probability to every possible position |
| **Randomized Sampling** | Sample subset of poses for computational efficiency |
| **Monte Carlo Localization** | Particle filter – uses weighted particles |
| **Resampling** | Remove low-weight particles, add new ones around high-weight |
| **Convergence** | Particles agree on robot position after enough iterations |
| **Nav2 AMCL** | Ready-to-use implementation with configurable parameters |
| **Recovery** | Random particle generation when robot gets lost |
| **Robot Control (No Joystick)** | Use `ros2 topic pub` commands to move the robot |

---

## References

- **Main Course**: "Self-Driving and ROS 2: Learn by Doing - Map & Localization" (Udemy, Section 9)
- [Link to Course](https://www.udemy.com/course/self-driving-and-ros-2-learn-by-doing-map-localization/)
- Nav2 AMCL Documentation: https://navigation.ros.org/configuration/packages/configuring-amcl.html
- ROS 2 Documentation