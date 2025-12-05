```markdown

---
id: robotics-fundamentals
title: Robotics Fundamentals
sidebar_label: Robotics Fundamentals
---


# Robotics Fundamentals

## Learning Outcomes

Upon completion of this chapter, you will be able to:

*   Define fundamental robotic concepts and terminology, including degrees of freedom, workspace, and kinematics.
*   Explain the principles of robot control and trajectory planning.
*   Implement basic robotic algorithms using Python and the Robot Operating System (ROS).
*   Design and build a simple robot platform capable of performing basic tasks.

## Overview

This chapter lays the groundwork for understanding physical AI and humanoid robotics.  We'll begin by defining essential robotic concepts, exploring the mathematical foundations of robot kinematics and control, and introducing the Robot Operating System (ROS) as a powerful tool for robotic development.  We will then move from theory to practice, utilizing Python and ROS to implement basic robotic algorithms. Finally, we'll guide you through building a simple robot platform to solidify your understanding and prepare you for more advanced topics in subsequent chapters.

## Key Concepts

*   **Degrees of Freedom (DOF):** The number of independent parameters that define a robot's configuration.
*   **Workspace:** The volume of space that a robot's end-effector can reach.
*   **Kinematics:** The study of the geometry of motion without considering the forces that cause it.  This includes forward kinematics (calculating end-effector pose from joint angles) and inverse kinematics (calculating joint angles from desired end-effector pose).
*   **Trajectory Planning:** Generating a sequence of configurations that a robot must follow to perform a task.
*   **Robot Control:** Implementing algorithms to ensure the robot follows the desired trajectory, compensating for errors and disturbances.
*   **Sensors:** Devices that measure the robot's internal state (e.g., joint angles, motor currents) and the external environment (e.g., distance to objects, ambient light).
*   **Actuators:** Devices that enable the robot to move (e.g., motors, pneumatic cylinders).
*   **Robot Operating System (ROS):** A flexible framework for writing robot software. It provides tools and libraries for communication, control, perception, and more.

## Theory

### Forward Kinematics

Forward kinematics calculates the position and orientation of the robot's end-effector given the joint angles. The Denavit-Hartenberg (DH) convention is a standard method for describing the kinematic structure of robots.

Each link *i* is assigned a coordinate frame based on the following parameters:

*   *a<sub>i</sub>*: Link length - distance between *z<sub>i</sub>* and *z<sub>i+1</sub>* measured along *x<sub>i</sub>*.
*   *α<sub>i</sub>*: Link twist - angle between *z<sub>i</sub>* and *z<sub>i+1</sub>* measured about *x<sub>i</sub>*.
*   *d<sub>i</sub>*: Link offset - distance between *x<sub>i</sub><sub>-1</sub>* and *x<sub>i</sub>* measured along *z<sub>i</sub>*.
*   *θ<sub>i</sub>*: Joint angle - angle between *x<sub>i</sub><sub>-1</sub>* and *x<sub>i</sub>* measured about *z<sub>i</sub>*.

The transformation matrix from frame *i-1* to frame *i* is given by:

```
T_{i-1,i} = \begin{bmatrix}
    cos(θ_i) & -sin(θ_i)cos(α_i) & sin(θ_i)sin(α_i) & a_i cos(θ_i) \\
    sin(θ_i) & cos(θ_i)cos(α_i) & -cos(θ_i)sin(α_i) & a_i sin(θ_i) \\
    0 & sin(α_i) & cos(α_i) & d_i \\
    0 & 0 & 0 & 1
\end{bmatrix}
```

The transformation from the base frame (0) to the end-effector frame (n) is then:

```
T_{0,n} = T_{0,1} T_{1,2} ... T_{n-1,n}
```

This matrix represents the pose (position and orientation) of the end-effector with respect to the base frame.

### Inverse Kinematics

Inverse kinematics involves finding the joint angles that achieve a desired end-effector pose.  This is generally more complex than forward kinematics and may have multiple solutions, no solutions, or closed-form solutions may not exist.  Numerical methods, such as iterative solvers, are often used.

### Trajectory Planning

A simple trajectory planning method involves creating a smooth path between two points using polynomial interpolation. For example, a cubic polynomial can be used to ensure smooth velocity and acceleration profiles:

```
θ(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3
```

where *θ(t)* is the joint angle at time *t*, and *a<sub>0</sub>, a<sub>1</sub>, a<sub>2</sub>, a<sub>3</sub>* are coefficients determined by the initial and final conditions (position, velocity).

### PID Control

Proportional-Integral-Derivative (PID) control is a widely used feedback control algorithm.  The control signal *u(t)* is calculated as:

```
u(t) = K_p e(t) + K_i ∫e(τ) dτ + K_d de(t)/dt
```

where:

*   *e(t) = desired value - actual value* (error)
*   *K<sub>p</sub>* is the proportional gain
*   *K<sub>i</sub>* is the integral gain
*   *K<sub>d</sub>* is the derivative gain

## Practical Examples (Python/ROS Code)

```python
# Example ROS node to control a robot joint using PID control
import rospy
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState

class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, setpoint, process_variable, dt):
        error = setpoint - process_variable
        self.integral += error * dt
        derivative = (error - self.previous_error) / dt

        output = self.kp * error + self.ki * self.integral + self.kd * derivative

        self.previous_error = error
        return output

class JointController:
    def __init__(self, joint_name, kp, ki, kd):
        self.joint_name = joint_name
        self.pid_controller = PIDController(kp, ki, kd)
        self.joint_state = None

        self.command_pub = rospy.Publisher(f'/{joint_name}_controller/command', Float64, queue_size=10)
        rospy.Subscriber('/joint_states', JointState, self.joint_state_callback)

    def joint_state_callback(self, msg):
        try:
            index = msg.name.index(self.joint_name)
            self.joint_state = msg.position[index]
        except ValueError:
            rospy.logwarn(f"Joint {self.joint_name} not found in joint_states")

    def update(self, setpoint, dt):
        if self.joint_state is not None:
            control_output = self.pid_controller.compute(setpoint, self.joint_state, dt)
            self.command_pub.publish(control_output)


def main():
    rospy.init_node('joint_control_node')

    joint_name = rospy.get_param('~joint_name', 'joint1')  # Get joint name from parameter server
    kp = rospy.get_param('~kp', 1.0)
    ki = rospy.get_param('~ki', 0.1)
    kd = rospy.get_param('~kd', 0.01)

    controller = JointController(joint_name, kp, ki, kd)

    rate = rospy.Rate(100) # 100 Hz
    setpoint = 1.0 # Desired joint angle (in radians)

    while not rospy.is_shutdown():
        controller.update(setpoint, 0.01) # dt = 0.01 seconds
        rate.sleep()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
```

**Explanation:**

1.  **PIDController Class:** Implements the PID control algorithm. It takes *Kp*, *Ki*, and *Kd* gains as input and provides a `compute` method to calculate the control output based on the setpoint, process variable (actual joint angle), and time step.
2.  **JointController Class:** Manages the control of a single robot joint.
    *   It subscribes to the `/joint_states` topic to receive joint angle information.
    *   It publishes control commands to the `/{joint_name}_controller/command` topic, which is typically handled by a ROS controller (e.g., `effort_controllers/JointPositionController`).
    *   The `update` method calls the `PIDController` to compute the control output and publishes it.
3.  **main() Function:**
    *   Initializes the ROS node.
    *   Retrieves the joint name and PID gains from the ROS parameter server. This allows for easy configuration of the controller.
    *   Creates a `JointController` instance.
    *   Runs a loop that continuously updates the controller and publishes control commands at a rate of 100 Hz.

**ROS Setup (Example):**

You'll need a ROS-enabled robot model (e.g., using URDF) and a controller configuration file.  Here's a minimal example (replace 'my_robot' and 'joint1' with your actual robot and joint names):

**`my_robot_control/config/joint1_control.yaml`:**

```yaml
joint1_position_controller:
  type: effort_controllers/JointPositionController
  joint: joint1
  pid: {p: 1.0, i: 0.1, d: 0.01}
```

**`my_robot_control/launch/joint_control.launch`:**

```xml
<launch>
  <rosparam file="$(find my_robot_control)/config/joint1_control.yaml" command="load"/>

  <node name="joint1_position_controller_spawner" pkg="controller_manager" type="spawner" respawn="false"
        ns="/" output="screen" args="joint1_position_controller" />

  <node name="joint_control_node" pkg="my_robot_control" type="joint_control.py" output="screen">
    <param name="joint_name" value="joint1"/>
    <param name="kp" value="1.0"/>
    <param name="ki" value="0.1"/>
    <param name="kd" value="0.01"/>
  </node>
</launch>
```

**To run this example:**

1.  Create the `my_robot_control` package and the `config` and `launch` directories within it.
2.  Save the above YAML and XML files.
3.  Save the Python code as `joint_control.py` in the `my_robot_control/scripts` directory. Make it executable (`chmod +x joint_control.py`).
4.  Launch your robot model simulation (e.g., using Gazebo).  Make sure the `/joint_states` topic is being published.
5.  Run the launch file: `roslaunch my_robot_control joint_control.launch`

## Hands-on Lab (Step-by-Step)

**Objective:** Control a simulated robot joint using ROS and the PID controller code from the previous example.

**Materials:**

*   ROS installed and configured (e.g., using Ubuntu)
*   A simulated robot model with joint states published (e.g., using Gazebo)

**Steps:**

1.  **Set up your ROS environment:**  Source your ROS environment setup file (e.g., `source /opt/ros/noetic/setup.bash`).
2.  **Create a ROS package:**  Create a ROS package called `my_robot_control` using the `catkin_create_pkg` command:
    ```bash
    mkdir -p ~/catkin_ws/src
    cd ~/catkin_ws/src
    catkin_create_pkg my_robot_control rospy std_msgs sensor_msgs controller_manager effort_controllers
    cd ~/catkin_ws
    catkin_make
    source devel/setup.bash
    ```
3.  **Create the controller configuration file:**  Create the directory `my_robot_control/config` and save the `joint1_control.yaml` file (from the Practical Examples section) in it.  Modify the `joint:` parameter to match the name of the joint you want to control in your simulated robot model.
4.  **Create the launch file:** Create the directory `my_robot_control/launch` and save the `joint_control.launch` file (from the Practical Examples section) in it. Modify the `<param name="joint_name"` value to match the joint name in your simulation. Also, adjust the `kp`, `ki`, and `kd` values as needed.
5.  **Save the Python code:**  Create the directory `my_robot_control/scripts` and save the Python code (from the Practical Examples section) as `joint_control.py` in it.  Make the script executable: `chmod +x ~/catkin_ws/src/my_robot_control/scripts/joint_control.py`.
6.  **Launch the robot simulation:**  Start your robot simulation in Gazebo (or a similar simulator). Ensure that the `/joint_states` topic is being published with the correct joint names and positions.  For example, if you're using a URDF, you may need to use a `robot_state_publisher` node.
7.  **Run the launch file:**  In a new terminal, run the launch file: `roslaunch my_robot_control joint_control.launch`.
8.  **Observe the robot's behavior:**  Observe the joint's movement in the Gazebo simulation. It should move towards the setpoint (1.0 radians in the example code).
9.  **Tune the PID gains:**  Adjust the `kp`, `ki`, and `kd` parameters in the `joint_control.launch` file to improve the controller's performance.  Experiment with different values to see how they affect the robot's response. You can also use `rqt_reconfigure` to dynamically adjust the gains while the node is running (requires adding dynamic reconfigure to the Python code and the launch file).  Observe the effect of each gain:
    *   **Kp (Proportional):**  Increasing Kp will make the robot move faster towards the setpoint, but too high a value can lead to oscillations or instability.
    *   **Ki (Integral):**  Increasing Ki will help eliminate steady-state errors, but too high a value can also cause oscillations and slow down the response.
    *   **Kd (Derivative):**  Increasing Kd will damp oscillations and improve stability, but too high a value can make the system sluggish and sensitive to noise.

## Project (Hardware + Steps)

**Project:** Build a simple two-wheeled robot with remote control.

**Hardware:**

*   Arduino Uno or similar microcontroller
*   Two DC motors with gearboxes
*   Motor driver (e.g., L298N)
*   Two wheels
*   Chassis (3D printed or laser cut from acrylic)
*   Bluetooth module (e.g., HC-05)
*   Battery pack
*   Jumper wires

**Steps:**

1.  **Design the Chassis:** Design a simple chassis that can hold the motors, wheels, and Arduino. You can use CAD software to design the chassis for 3D printing or laser cutting. A simple rectangular shape with mounting holes for the motors and Arduino is sufficient.
2.  **Assemble the Mechanical Platform:** Attach the motors to the chassis. Connect the wheels to the motor shafts. Mount the Arduino and motor driver on the chassis.
3.  **Wire the Electronics:**
    *   Connect the motors to the motor driver.
    *   Connect the motor driver to the Arduino (digital pins for motor control signals, and 5V/GND for power).
    *   Connect the Bluetooth module to the Arduino (digital pins for RX and TX).
    *   Connect the battery pack to the motor driver and Arduino (check voltage ratings!).
4.  **Program the Arduino:**  Write Arduino code to:
    *   Receive commands from the Bluetooth module.  These commands will represent desired motor speeds (e.g., 'F' for forward, 'B' for backward, 'L' for left, 'R' for right, 'S' for stop).
    *   Control the motors using the motor driver based on the received commands.  Use PWM to control the motor speed.  Implement a simple control algorithm (e.g., proportional control) to maintain the desired speed.
5.  **Create a Bluetooth Control App:** Develop a simple Android or iOS app (or use an existing Bluetooth terminal app) to send commands to the Arduino via Bluetooth. The app should have buttons for forward, backward, left, right, and stop.
6.  **Test and Calibrate:**
    *   Power on the robot.
    *   Pair the Bluetooth module with your phone or tablet.
    *   Open the Bluetooth control app and send commands to the robot.
    *   Adjust the motor control parameters in the Arduino code to achieve smooth and responsive control. Calibrate the motor speeds so that the robot moves straight forward when commanded to do so.

**Arduino Code Example (Simplified):**

```arduino
// Motor Driver Pins
const int motor1Pin1 = 8;
const int motor1Pin2 = 9;
const int motor2Pin1 = 10;
const int motor2Pin2 = 11;
const int motor1Enable = 5;
const int motor2Enable = 6;

// Bluetooth Pins
const int bluetoothRx = 2;
const int bluetoothTx = 3;

void setup() {
  Serial.begin(9600);
  pinMode(motor1Pin1, OUTPUT);
  pinMode(motor1Pin2, OUTPUT);
  pinMode(motor2Pin1, OUTPUT);
  pinMode(motor2Pin2, OUTPUT);
  pinMode(motor1Enable, OUTPUT);
  pinMode(motor2Enable, OUTPUT);

  // Set initial motor speeds to 0
  analogWrite(motor1Enable, 0);
  analogWrite(motor2Enable, 0);
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    processCommand(command);
  }
}

void processCommand(char command) {
  switch (command) {
    case 'F':  // Forward
      moveForward();
      break;
    case 'B':  // Backward
      moveBackward();
      break;
    case 'L':  // Left
      turnLeft();
      break;
    case 'R':  // Right
      turnRight();
      break;
    case 'S':  // Stop
      stopMotors();
      break;
    default:
      stopMotors();
      break;
  }
}

void moveForward() {
  analogWrite(motor1Enable, 150);  //Adjust speed as needed
  analogWrite(motor2Enable, 150);

  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);

  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
}

void moveBackward() {
  analogWrite(motor1Enable, 150);  //Adjust speed as needed
  analogWrite(motor2Enable, 150);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);

  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
}

void turnLeft() {
  analogWrite(motor1Enable, 150);  //Adjust speed as needed
  analogWrite(motor2Enable, 150);

  digitalWrite(motor1Pin1, LOW);
  digitalWrite(motor1Pin2, HIGH);

  digitalWrite(motor2Pin1, HIGH);
  digitalWrite(motor2Pin2, LOW);
}

void turnRight() {
  analogWrite(motor1Enable, 150);  //Adjust speed as needed
  analogWrite(motor2Enable, 150);

  digitalWrite(motor1Pin1, HIGH);
  digitalWrite(motor1Pin2, LOW);

  digitalWrite(motor2Pin1, LOW);
  digitalWrite(motor2Pin2, HIGH);
}

void stopMotors() {
  analogWrite(motor1Enable, 0);
  analogWrite(motor2Enable, 0);
}
```

## Quiz

1.  What does DOF stand for in robotics?
    a) Degrees of Freedom
    b) Depth of Field
    c) Data Output Format
    d) Direct Orbital Flight

2.  What is the purpose of forward kinematics?
    a) To calculate joint angles from a desired end-effector pose.
    b) To calculate the end-effector pose from given joint angles.
    c) To control the robot's motors directly.
    d) To plan the robot's trajectory.

3.  What is the purpose of the PID control algorithm?
    a) To perform path planning.
    b) To estimate the robot's pose.
    c) To control a system by minimizing the error between a desired value and the actual value.
    d) To simulate robot dynamics.

4.  What is ROS?
    a) A type of robot actuator.
    b) A type of robot sensor.
    c) A flexible framework for writing robot software.
    d) A programming language for robotics.

5.  What is the Denavit-Hartenberg (DH) convention used for?
    a) Controlling motor speed.
    b) Describing the kinematic structure of robots.
    c) Planning robot trajectories.
    d) Detecting obstacles.

**Answers:**

1.  a) Degrees of Freedom
2.  b) To calculate the end-effector pose from given joint angles.
3.  c) To control a system by minimizing the error between a desired value and the actual value.
4.  c) A flexible framework for writing robot software.
5.  b) Describing the kinematic structure of robots.
```