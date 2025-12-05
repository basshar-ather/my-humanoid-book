```markdown

---
id: introduction
title: Chapter 1: Introduction to Humanoid Robotics
sidebar_label: Introduction
---


# Chapter 1: Introduction to Humanoid Robotics

**Learning Outcomes:**

*   Understand the core principles and motivations behind humanoid robotics.
*   Identify key components and subsystems of a typical humanoid robot.
*   Apply fundamental kinematic principles to analyze and control humanoid robot motion.
*   Implement basic control algorithms for humanoid robot joint control in simulation.

**Overview:**

Humanoid robotics is a rapidly evolving field focused on developing robots that mimic the form and function of humans. This chapter provides an introduction to this exciting domain, covering the fundamental concepts, key components, and basic control strategies involved in designing and building humanoid robots. We will explore the motivations behind humanoid robots, the challenges they face, and the potential applications they offer, ranging from assisting in hazardous environments to providing companionship and entertainment. This chapter lays the groundwork for understanding the more advanced topics covered in subsequent chapters.

**Key Concepts:**

*   **Degrees of Freedom (DoF):**  The number of independent parameters that define the configuration of a mechanical system.
*   **Kinematics:** The study of motion without considering the forces that cause it.  Forward kinematics determines the end-effector position given joint angles, while inverse kinematics determines joint angles given the desired end-effector position.
*   **Dynamics:** The study of motion considering the forces and torques that cause it.
*   **Actuation:** The process of converting energy into motion, typically using electric motors, hydraulic actuators, or pneumatic actuators.
*   **Sensing:**  The use of sensors to perceive the environment, including vision sensors (cameras), force/torque sensors, and inertial measurement units (IMUs).
*   **Control:**  The process of regulating the behavior of a robot using feedback from sensors.
*   **Human-Robot Interaction (HRI):** The study of the interactions between humans and robots.
*   **Zero Moment Point (ZMP):** A point on the ground plane about which the sum of all moments due to inertial forces and gravity acting on the robot is zero. Maintaining ZMP within the support polygon is crucial for stable walking.
*   **Support Polygon:** The area enclosed by the contact points of the robot with the ground.

**Theory:**

### 1.1 Kinematics

Kinematics is essential for controlling a humanoid robot. We will focus on forward and inverse kinematics.

**1.1.1 Forward Kinematics:**

Forward kinematics determines the position and orientation of the end-effector (e.g., a hand or foot) given the robot's joint angles. This is typically achieved using Denavit-Hartenberg (DH) parameters to describe the relationship between each link in the robot's kinematic chain.

The homogeneous transformation matrix between link *i-1* and link *i* is given by:

```
T_{i-1,i} = Rot(z, θ_i) * Trans(0, 0, d_i) * Trans(a_i, 0, 0) * Rot(x, α_i)
```

Where:

*   `θ_i` is the joint angle.
*   `d_i` is the link offset.
*   `a_i` is the link length.
*   `α_i` is the link twist.

The transformation from the base frame (frame 0) to the end-effector frame (frame *n*) is then the product of these individual transformations:

```
T_{0,n} = T_{0,1} * T_{1,2} * ... * T_{n-1,n}
```

The position and orientation of the end-effector can then be extracted from the `T_{0,n}` matrix.

**1.1.2 Inverse Kinematics:**

Inverse kinematics determines the joint angles required to achieve a desired end-effector position and orientation. This is a more challenging problem than forward kinematics, as there may be multiple solutions, no solutions, or singularities. Analytical and numerical methods are used to solve the inverse kinematics problem.

*   **Analytical Solutions:**  Possible for robots with simple kinematic structures. Involves solving a set of equations derived from the forward kinematics equations.
*   **Numerical Solutions:**  Used for more complex robots.  Iterative methods, such as the Jacobian transpose method or the damped least squares method, are used to find a solution that minimizes the error between the desired and actual end-effector pose.

The Jacobian matrix, *J*, relates joint velocities to end-effector velocities:

```
v = J * q̇
```

Where:

*   `v` is the end-effector velocity (linear and angular).
*   `q̇` is the vector of joint velocities.

A common numerical approach to inverse kinematics is to update the joint angles based on the Jacobian:

```
q̇ = J⁺ * v
```

Where `J⁺` is the pseudo-inverse of the Jacobian.

### 1.2 Dynamics

Dynamics relates the forces and torques acting on the robot to its motion.  It is used for simulating robot behavior and designing controllers that can achieve desired trajectories.

The general equation of motion for a robot is:

```
M(q)q̈ + C(q, q̇)q̇ + G(q) = τ
```

Where:

*   `M(q)` is the inertia matrix.
*   `C(q, q̇)` is the Coriolis and centrifugal forces matrix.
*   `G(q)` is the gravity vector.
*   `τ` is the vector of joint torques.
*   `q` is the vector of joint angles.
*   `q̇` is the vector of joint velocities.
*   `q̈` is the vector of joint accelerations.

### 1.3 Control

Control algorithms are used to regulate the motion of the robot and achieve desired goals. A common control strategy is Proportional-Integral-Derivative (PID) control.

The PID control law is given by:

```
τ = K_p * e(t) + K_i * ∫e(t) dt + K_d * de(t)/dt
```

Where:

*   `τ` is the control torque.
*   `e(t)` is the error between the desired and actual joint angle.
*   `K_p`, `K_i`, and `K_d` are the proportional, integral, and derivative gains, respectively.

**Practical Examples (Python/ROS Code):**

Here's a simple example of forward kinematics calculation using the `SymPy` library in Python. This example assumes a simple 2-link planar robot.

```python
import sympy as sp
import numpy as np

# Define symbolic variables
theta1, theta2, a1, a2 = sp.symbols('theta1 theta2 a1 a2')

# Define the homogeneous transformation matrices
T01 = sp.Matrix([[sp.cos(theta1), -sp.sin(theta1), 0, 0],
                 [sp.sin(theta1), sp.cos(theta1), 0, 0],
                 [0, 0, 1, 0],
                 [0, 0, 0, 1]])

T12 = sp.Matrix([[sp.cos(theta2), -sp.sin(theta2), 0, a1],
                 [sp.sin(theta2), sp.cos(theta2), 0, 0],
                 [0, 0, 1, 0],
                 [0, 0, 0, 1]])

# Calculate the transformation from base to end-effector
T02 = T01 * T12

# Extract the position of the end-effector
x = T02[0, 3]
y = T02[1, 3]

# Print the symbolic expressions for x and y
print("x =", x)
print("y =", y)

# Example: Evaluate for specific values
theta1_val = np.pi/4  # 45 degrees
theta2_val = np.pi/6  # 30 degrees
a1_val = 1
a2_val = 1

x_val = x.evalf(subs={theta1: theta1_val, theta2: theta2_val, a1: a1_val, a2: a2_val})
y_val = y.evalf(subs={theta1: theta1_val, theta2: theta2_val, a1: a1_val, a2: a2_val})

print("x value:", x_val)
print("y value:", y_val)
```

**Explanation:**

1.  **Import Libraries:** Imports `SymPy` for symbolic calculations and `NumPy` for numerical evaluation.
2.  **Define Symbolic Variables:** Defines symbolic variables for joint angles (`theta1`, `theta2`) and link lengths (`a1`, `a2`).
3.  **Define Transformation Matrices:** Creates homogeneous transformation matrices `T01` and `T12` representing the transformations between the robot's links.
4.  **Calculate Overall Transformation:** Computes the transformation matrix `T02` from the base frame to the end-effector frame.
5.  **Extract End-Effector Position:** Extracts the x and y coordinates of the end-effector from `T02`.
6.  **Evaluate for Specific Values:**  Demonstrates how to substitute numerical values for the symbolic variables and evaluate the expressions for `x` and `y`.

This code provides a starting point for understanding how to perform forward kinematics calculations in Python.

**Hands-on Lab: Simulating a Simple Humanoid Joint in ROS**

**Objective:**  Simulate a single joint of a humanoid robot in ROS using Gazebo and control it with a simple PID controller.

**Prerequisites:**

*   ROS (Robot Operating System) installed and configured (e.g., Noetic, Humble)
*   Gazebo simulator installed

**Steps:**

1.  **Create a ROS Workspace:**

    ```bash
    mkdir -p ~/catkin_ws/src
    cd ~/catkin_ws/src
    catkin_init_workspace
    cd ~/catkin_ws
    catkin_make
    source devel/setup.bash
    ```

2.  **Create a ROS Package:**

    ```bash
    cd ~/catkin_ws/src
    catkin_create_pkg humanoid_lab rospy roscpp sensor_msgs std_msgs geometry_msgs
    cd ~/catkin_ws
    catkin_make
    source devel/setup.bash
    ```

3.  **Create a URDF Model:** Create a file named `single_joint.urdf` in the `humanoid_lab/urdf` directory (create the directory if it doesn't exist).

    ```xml
    <?xml version="1.0"?>
    <robot name="single_joint">
      <link name="base_link">
        <visual>
          <geometry>
            <box size="0.1 0.1 0.1"/>
          </geometry>
          <material name="blue">
            <color rgba="0 0 1 1"/>
          </material>
        </visual>
        <collision>
          <geometry>
            <box size="0.1 0.1 0.1"/>
          </geometry>
        </collision>
      </link>

      <link name="joint_link">
        <visual>
          <geometry>
            <box size="0.1 0.1 0.1"/>
          </geometry>
          <material name="red">
            <color rgba="1 0 0 1"/>
          </material>
        </visual>
        <collision>
          <geometry>
            <box size="0.1 0.1 0.1"/>
          </geometry>
        </collision>
      </link>

      <joint name="joint1" type="revolute">
        <parent link="base_link"/>
        <child link="joint_link"/>
        <origin xyz="0 0 0.1" rpy="0 0 0"/>
        <axis xyz="0 1 0"/>
        <limit lower="-3.14" upper="3.14" effort="1000" velocity="10"/>
      </joint>

    </robot>
    ```

4.  **Create a Launch File:** Create a file named `single_joint.launch` in the `humanoid_lab/launch` directory (create the directory if it doesn't exist).

    ```xml
    <launch>
      <param name="robot_description" command="$(find xacro)/xacro --inorder $(find humanoid_lab)/urdf/single_joint.urdf" />

      <node name="spawn_gazebo_model" pkg="gazebo_ros" type="spawn_model"
            args="-urdf -param robot_description -model single_joint"
            output="screen" />

      <node name="robot_state_publisher" pkg="robot_state_publisher" type="robot_state_publisher"
            respawn="false" output="screen">
        <remap from="/joint_states" to="joint_states" />
      </node>

      <node name="joint_state_publisher" pkg="joint_state_publisher" type="joint_state_publisher" />
    </launch>
    ```

5.  **Create a PID Controller Node (Python):** Create a file named `pid_controller.py` in the `humanoid_lab/scripts` directory (create the directory if it doesn't exist).  Make it executable using `chmod +x pid_controller.py`.

    ```python
    #!/usr/bin/env python
    import rospy
    from std_msgs.msg import Float64
    from sensor_msgs.msg import JointState

    class PIDController:
        def __init__(self):
            rospy.init_node('pid_controller', anonymous=True)

            # PID gains
            self.Kp = 1.0
            self.Ki = 0.1
            self.Kd = 0.01

            # Initialize variables
            self.setpoint = 1.0  # Desired joint angle (e.g., 1 radian)
            self.prev_error = 0.0
            self.integral = 0.0

            # Publishers and Subscribers
            self.joint_pub = rospy.Publisher('/joint1_controller/command', Float64, queue_size=10)
            rospy.Subscriber('/joint_states', JointState, self.joint_state_callback)

            self.rate = rospy.Rate(100) # 100 Hz

        def joint_state_callback(self, msg):
            try:
                current_angle = msg.position[0] # Assuming only one joint
            except IndexError:
                rospy.logwarn("Joint state message does not contain expected data.")
                return

            # Calculate error
            error = self.setpoint - current_angle

            # PID calculations
            self.integral += error * (1.0/100.0) # dt = 1/rate
            derivative = (error - self.prev_error) * 100.0
            output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

            # Publish command
            self.joint_pub.publish(output)

            # Update previous error
            self.prev_error = error

        def run(self):
            while not rospy.is_shutdown():
                self.rate.sleep()

    if __name__ == '__main__':
        try:
            controller = PIDController()
            controller.run()
        except rospy.ROSInterruptException:
            pass
    ```

6.  **Create Controller Configuration:**  Create `joint1_controller.yaml` inside the `humanoid_lab/config` folder (create it if it does not exist).

    ```yaml
    joint1_controller:
      type: effort_controllers/JointEffortController
      joint: joint1
      pid: {p: 10.0, i: 0.01, d: 1.0} # Example PID gains
    ```

7.  **Modify Launch File to include the controllers:** Add these lines to your `single_joint.launch` file, before the `robot_state_publisher` node:

    ```xml
      <rosparam file="$(find humanoid_lab)/config/joint1_controller.yaml" command="load"/>

      <node name="joint1_controller_spawner" pkg="controller_manager" type="spawner" respawn="false"
            ns="/" output="screen" args="joint1_controller"/>

      <node name="robot_state_publisher" pkg="robot_state_publisher" type="robot_state_publisher"
            respawn="false" output="screen">
        <remap from="/joint_states" to="joint_states" />
      </node>

    ```

8.  **Run the Simulation:**

    *   Open a new terminal and run `roscore`.
    *   Open another terminal, navigate to your `catkin_ws` and run `catkin_make`.  Then, run `source devel/setup.bash`.
    *   Run the launch file: `roslaunch humanoid_lab single_joint.launch`
    *   Open another terminal, navigate to your `catkin_ws` and run `source devel/setup.bash`.
    *   Run the PID controller node: `rosrun humanoid_lab pid_controller.py`

**Explanation:**

*   The URDF file defines the robot model with two links connected by a revolute joint.
*   The launch file starts Gazebo, spawns the robot model, and starts the `robot_state_publisher` node.
*   The PID controller node subscribes to the `/joint_states` topic to get the current joint angle and publishes commands to the `/joint1_controller/command` topic to control the joint.  The controller configuration is loaded from a YAML file.

**Expected Results:**

You should see a simple robot with one joint in Gazebo. The joint should move towards the setpoint defined in the `pid_controller.py` node (initially 1 radian).  You can modify the PID gains and the setpoint to observe the effect on the joint's behavior.

**Project: Building a Simple Two-Link Humanoid Leg**

**Hardware:**

*   2 x Servo Motors (e.g., Dynamixel AX-12A or similar)
*   Microcontroller (e.g., Arduino, Raspberry Pi Pico)
*   Power Supply (compatible with servo motors)
*   3D-printed or laser-cut parts for the leg structure (two links and a base)
*   Screws, nuts, and bolts for assembly
*   Wiring and connectors

**Software:**

*   Arduino IDE or similar programming environment
*   Servo control library

**Steps:**

1.  **Design the Leg Structure:** Design the 3D-printable or laser-cut parts for the leg structure.  This should consist of two links (representing the upper and lower leg) and a base. Ensure the design allows for mounting the servo motors at the joints.

2.  **3D Print or Laser Cut the Parts:**  Fabricate the designed parts using a 3D printer or laser cutter.

3.  **Assemble the Leg:**  Assemble the leg structure by connecting the links to the servo motors using screws and nuts.

4.  **Connect the Electronics:** Connect the servo motors to the microcontroller.  Connect the power supply to the servo motors and the microcontroller.

5.  **Write the Control Code:** Write the Arduino code (or equivalent) to control the servo motors.  This code should allow you to set the angles of the two joints. You can use potentiometers to control the servo angles or implement a simple inverse kinematics function to achieve desired foot positions.

    ```arduino
    #include <Servo.h>

    Servo servo1;
    Servo servo2;

    int servo1Pin = 9;
    int servo2Pin = 10;

    void setup() {
      servo1.attach(servo1Pin);
      servo2.attach(servo2Pin);
      Serial.begin(9600);
    }

    void loop() {
      // Example: Sweep the servos
      for (int pos = 0; pos <= 180; pos += 1) {
        servo1.write(pos);
        servo2.write(180 - pos);
        delay(15);
      }
      for (int pos = 180; pos >= 0; pos -= 1) {
        servo1.write(pos);
        servo2.write(180 - pos);
        delay(15);
      }

      // Example: Read potentiometer values and map to servo angles
      // int pot1Value = analogRead(A0);
      // int pot2Value = analogRead(A1);
      // int angle1 = map(pot1Value, 0, 1023, 0, 180);
      // int angle2 = map(pot2Value, 0, 1023, 0, 180);
      // servo1.write(angle1);
      // servo2.write(angle2);
      // delay(15);


      //Example: Set fixed position.  Uncomment to use.
      //servo1.write(90); //set servo1 to 90 degrees
      //servo2.write(45); //set servo2 to 45 degrees
      //delay(15);
    }
    ```

6.  **Test and Calibrate:** Test the leg and calibrate the servo motor positions to ensure accurate movement.

7.  **Implement Basic Motion:** Implement basic motion patterns, such as lifting the leg, moving it forward, and placing it back down.

**Quiz:**

1.  What is the primary goal of humanoid robotics?
    a) To develop robots that can perform tasks faster than humans.
    b) To develop robots that mimic the form and function of humans.
    c) To develop robots that can explore deep space.
    d) To develop robots that can replace humans in all tasks.

2.  What is the significance of the Zero Moment Point (ZMP) in humanoid robot walking?
    a) It is the point where the robot's center of mass is located.
    b) It is the point about which the sum of all moments due to inertial forces and gravity acting on the robot is zero. Maintaining ZMP within the support polygon is crucial for stable walking.
    c) It is the point where the robot's sensors are located.
    d) It is the point where the robot's actuators are located.

3.  Which of the following is NOT a key area of study in humanoid robotics?
    a) Kinematics
    b) Dynamics
    c) Control
    d) Astrophysics

4.  What is the purpose of forward kinematics?
    a) To determine the joint angles required to achieve a desired end-effector position and orientation.
    b) To determine the end-effector position and orientation given the robot's joint angles.
    c) To control the robot's motion.
    d) To simulate the robot's behavior.

5.  What does PID stand for in control systems?
    a) Proportional-Integral-Differential
    b) Proportional-Independent-Derivative
    c) Proportional-Integral-Derivative
    d) Position-Integral-Derivative

**Answers:**

1.  b
2.  b
3.  d
4.  b
5.  c
```