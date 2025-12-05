```markdown

---
id: sensors-actuators
title: Sensors & Actuators
sidebar_label: Sensors & Actuators
---


# Sensors and Actuators

**Learning Outcomes:**

*   Understand the fundamental principles of various sensors and actuators used in humanoid robotics.
*   Analyze the characteristics and limitations of different sensor types, including vision, tactile, and inertial sensors.
*   Implement basic control algorithms for actuators commonly found in humanoid robots, such as servo motors and hydraulic systems.
*   Integrate sensors and actuators into a functional robotic system for locomotion, manipulation, and environmental perception.

**Overview:**

Humanoid robots rely heavily on sensors for perceiving their environment and actuators for interacting with it. This chapter will explore the key types of sensors and actuators used in physical AI and humanoid robotics, focusing on their underlying principles, characteristics, and practical applications. We will delve into the theoretical foundations of sensor data processing and actuator control, and provide hands-on examples using Python and ROS. Finally, we will discuss the integration of these components into a complete robotic system, enabling robots to perform complex tasks in dynamic environments.

**Key Concepts:**

*   **Sensors:** Devices that detect physical quantities and convert them into measurable signals.
*   **Actuators:** Devices that convert energy into motion, providing the robot with the ability to interact with the environment.
*   **Proprioception:** Sensing the robot's own internal state, such as joint angles and velocities.
*   **Exteroception:** Sensing the external environment, such as object positions and distances.
*   **Feedback Control:** Using sensor data to adjust actuator commands and achieve desired robot behavior.
*   **Sensor Fusion:** Combining data from multiple sensors to improve accuracy and robustness.
*   **Kinematics and Dynamics:** Mathematical models that describe the motion and forces of the robot.
*   **Degrees of Freedom (DOF):** The number of independent ways a robot can move.
*   **Servos:** Motors with integrated position feedback and control.
*   **Hysteresis:** The dependence of a system's output on its past inputs.
*   **Resolution:** The smallest change in a quantity that a sensor can detect.
*   **Accuracy:** The degree to which a sensor's measurement matches the true value.
*   **Precision:** The repeatability of a sensor's measurement.
*   **Drift:** The slow change in a sensor's output over time.

**Theory:**

**1. Sensor Principles:**

Sensors work by converting a physical quantity (e.g., force, temperature, light) into an electrical signal.  The relationship between the physical quantity and the electrical signal can be modeled mathematically.

*   **Voltage Output:**  V = K * P  (where V is voltage, P is the physical quantity, and K is the sensor's sensitivity).
*   **Current Output:** I = K * P  (where I is current, P is the physical quantity, and K is the sensor's sensitivity).

**2. Actuator Principles:**

Actuators convert electrical energy into mechanical motion.  The relationship between the electrical input and the mechanical output can be characterized by force/torque and speed.

*   **DC Motor Torque:** τ = k_t * I (where τ is torque, k_t is the torque constant, and I is the current).
*   **DC Motor Speed:** ω = (V - I * R) / k_e (where ω is angular speed, V is voltage, R is the armature resistance, and k_e is the back EMF constant).
*   **Gear Ratio:** N = ω_motor / ω_output (where N is the gear ratio, ω_motor is the motor speed, and ω_output is the output speed).  Torque is also amplified by the gear ratio, though there are efficiency losses. τ_output = N * τ_motor * efficiency.

**3. Feedback Control:**

Feedback control is used to regulate actuator behavior based on sensor feedback.  A common control scheme is Proportional-Integral-Derivative (PID) control.

*   **PID Control Law:** u(t) = K_p * e(t) + K_i * ∫e(t) dt + K_d * de(t)/dt (where u(t) is the control output, e(t) is the error signal (desired value - measured value), K_p is the proportional gain, K_i is the integral gain, and K_d is the derivative gain).

**4. Sensor Fusion (Kalman Filter):**

The Kalman Filter is a powerful algorithm for fusing data from multiple sensors to estimate the state of a system.

*   **State Update Equation:** x_k = x_{k-1} + K * (z_k - H * x_{k-1}) (where x_k is the estimated state at time k, x_{k-1} is the estimated state at time k-1, z_k is the measurement at time k, H is the observation matrix, and K is the Kalman gain).
*   **Kalman Gain Equation:** K = P_{k-1} * H' * (H * P_{k-1} * H' + R)^-1 (where P_{k-1} is the error covariance matrix at time k-1, and R is the measurement noise covariance matrix).

**Practical Examples (Python/ROS Code):**

**1. Reading Sensor Data (Example: IMU Sensor)**

```python
import rospy
from sensor_msgs.msg import Imu

def imu_callback(msg):
    # Access IMU data
    orientation_x = msg.orientation.x
    orientation_y = msg.orientation.y
    orientation_z = msg.orientation.z
    orientation_w = msg.orientation.w
    angular_velocity_x = msg.angular_velocity.x
    angular_velocity_y = msg.angular_velocity.y
    angular_velocity_z = msg.angular_velocity.z
    linear_acceleration_x = msg.linear_acceleration.x
    linear_acceleration_y = msg.linear_acceleration.y
    linear_acceleration_z = msg.linear_acceleration.z

    rospy.loginfo("Orientation: X=%f, Y=%f, Z=%f, W=%f", orientation_x, orientation_y, orientation_z, orientation_w)
    rospy.loginfo("Angular Velocity: X=%f, Y=%f, Z=%f", angular_velocity_x, angular_velocity_y, angular_velocity_z)
    rospy.loginfo("Linear Acceleration: X=%f, Y=%f, Z=%f", linear_acceleration_x, linear_acceleration_y, linear_acceleration_z)

def main():
    rospy.init_node('imu_reader', anonymous=True)
    rospy.Subscriber("/imu/data", Imu, imu_callback) # Replace with your IMU topic
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
```

**2. Controlling an Actuator (Example: Servo Motor)**

```python
import rospy
from std_msgs.msg import Float64

def main():
    rospy.init_node('servo_controller', anonymous=True)
    servo_pub = rospy.Publisher('/servo_joint_position_controller/command', Float64, queue_size=10) # Replace with your servo topic
    rate = rospy.Rate(10) # 10 Hz

    while not rospy.is_shutdown():
        # Example: Set servo to 0.5 radians
        servo_position = 0.5
        servo_pub.publish(servo_position)
        rospy.loginfo("Setting servo position to: %f", servo_position)
        rate.sleep()

if __name__ '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
```

**3. Simple PID Control (Example: Simulated Motor Control)**

```python
import time

class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.prev_error = 0
        self.integral = 0

    def update(self, setpoint, current_value, dt):
        error = setpoint - current_value
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.prev_error = error
        return output

# Example Usage (Simulated Motor)
if __name__ == '__main__':
    # PID parameters
    kp = 0.1
    ki = 0.01
    kd = 0.01

    # Controller initialization
    pid_controller = PIDController(kp, ki, kd)

    # Simulation parameters
    setpoint = 1.0 # Desired motor speed
    current_speed = 0.0 # Initial motor speed
    dt = 0.1 # Time step

    # Simulation loop
    for i in range(100):
        # Get control output
        control_output = pid_controller.update(setpoint, current_speed, dt)

        # Simulate motor response (simplified)
        current_speed += control_output * dt  # Assume control_output directly affects speed

        # Limit speed to avoid unrealistic values
        current_speed = max(0, min(current_speed, 2.0))  # Limiting speed between 0 and 2

        print(f"Setpoint: {setpoint:.2f}, Current Speed: {current_speed:.2f}, Control Output: {control_output:.2f}")
        time.sleep(dt)
```

**Hands-on Lab (Step-by-Step):**

**Objective:** Interface a force sensor with an Arduino and display the readings.

**Materials:**

*   Arduino Uno
*   Force Sensitive Resistor (FSR)
*   10k Ohm Resistor
*   Jumper Wires
*   Breadboard
*   USB Cable

**Steps:**

1.  **Wiring:**
    *   Connect one end of the FSR to 5V on the Arduino.
    *   Connect the other end of the FSR to one end of the 10k Ohm resistor.
    *   Connect the other end of the 10k Ohm resistor to ground (GND) on the Arduino.
    *   Connect the point between the FSR and the resistor to analog pin A0 on the Arduino.

2.  **Arduino Code:**

```arduino
const int FSR_PIN = A0; // Analog pin connected to FSR
const int RESISTANCE = 10000; // Resistance of the resistor in Ohms

void setup() {
  Serial.begin(9600);
}

void loop() {
  // Read the analog value from the FSR
  int sensorValue = analogRead(FSR_PIN);

  // Convert the analog value to resistance
  float voltage = sensorValue * (5.0 / 1023.0); // Assuming 5V reference
  float resistance = RESISTANCE * (5.0 / voltage - 1.0);

  // Print the raw sensor value and the calculated resistance
  Serial.print("Sensor Value: ");
  Serial.print(sensorValue);
  Serial.print(", Resistance: ");
  Serial.println(resistance);

  delay(100); // Delay for readability
}
```

3.  **Upload Code:** Upload the Arduino code to your Arduino Uno.

4.  **Monitor Output:** Open the Serial Monitor in the Arduino IDE (Tools > Serial Monitor).

5.  **Testing:** Apply pressure to the FSR.  Observe the changes in the sensor value and calculated resistance on the Serial Monitor. The resistance should decrease as pressure increases.

**Explanation:**

*   The FSR acts as a variable resistor, changing its resistance based on applied force.
*   The 10k Ohm resistor forms a voltage divider with the FSR.
*   The Arduino reads the voltage at the point between the FSR and the resistor, and converts it to a digital value.
*   The code converts the digital value back to a resistance value using the voltage divider equation.
*   The Serial Monitor displays the raw sensor reading and the calculated resistance.

**Project (Hardware + Steps):**

**Project Title:** Simple Robot Arm with Servo Control

**Hardware:**

*   Arduino Uno
*   3 x Servo Motors (e.g., SG90)
*   Robot Arm Kit (3 DOF or similar)
*   Potentiometers (3)
*   Jumper Wires
*   Breadboard
*   USB Cable

**Steps:**

1.  **Assemble Robot Arm:** Assemble the robot arm kit according to the manufacturer's instructions.

2.  **Connect Servos:** Connect the servo motors to the robot arm joints.

3.  **Wire Potentiometers:**
    *   Connect one end of each potentiometer to 5V on the Arduino.
    *   Connect the other end of each potentiometer to ground (GND) on the Arduino.
    *   Connect the middle pin (wiper) of each potentiometer to an analog pin (A0, A1, A2) on the Arduino.

4.  **Connect Servos to Arduino:** Connect the signal wires of the servo motors to digital pins on the Arduino (e.g., 9, 10, 11).

5.  **Arduino Code:**

```arduino
#include <Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;

const int potPin1 = A0;
const int potPin2 = A1;
const int potPin3 = A2;

const int servoPin1 = 9;
const int servoPin2 = 10;
const int servoPin3 = 11;

void setup() {
  servo1.attach(servoPin1);
  servo2.attach(servoPin2);
  servo3.attach(servoPin3);
  Serial.begin(9600);
}

void loop() {
  // Read potentiometer values
  int potValue1 = analogRead(potPin1);
  int potValue2 = analogRead(potPin2);
  int potValue3 = analogRead(potPin3);

  // Map potentiometer values to servo angles (0-180 degrees)
  int angle1 = map(potValue1, 0, 1023, 0, 180);
  int angle2 = map(potValue2, 0, 1023, 0, 180);
  int angle3 = map(potValue3, 0, 1023, 0, 180);

  // Write angles to servos
  servo1.write(angle1);
  servo2.write(angle2);
  servo3.write(angle3);

  // Print angles (optional)
  Serial.print("Angle 1: ");
  Serial.print(angle1);
  Serial.print(", Angle 2: ");
  Serial.print(angle2);
  Serial.print(", Angle 3: ");
  Serial.println(angle3);


  delay(15);
}
```

6.  **Upload Code:** Upload the Arduino code to your Arduino Uno.

7.  **Testing:** Rotate the potentiometers to control the position of the robot arm joints.

**Explanation:**

*   The potentiometers act as analog inputs, providing voltage values corresponding to their rotation.
*   The Arduino reads the analog values from the potentiometers.
*   The `map()` function scales the potentiometer values to the range of servo angles (0-180 degrees).
*   The `servo.write()` function sets the position of each servo motor to the corresponding angle.
*   Rotating the potentiometers changes the input voltages, which in turn changes the angles of the servo motors and the position of the robot arm.

**Quiz with Answers:**

1.  **What is the primary function of a sensor in a robot?**
    *   a) To convert electrical energy into mechanical motion.
    *   b) To detect physical quantities and convert them into measurable signals.
    *   c) To control the movement of the robot's joints.
    *   d) To provide power to the robot's actuators.
    **Answer: b)**

2.  **Which of the following is an example of an actuator?**
    *   a) Camera
    *   b) Accelerometer
    *   c) Servo Motor
    *   d) Force Sensor
    **Answer: c)**

3.  **What does PID stand for in the context of control systems?**
    *   a) Proportional-Integral-Digital
    *   b) Proportional-Iterative-Derivative
    *   c) Proportional-Integral-Derivative
    *   d) Programmable-Integrated-Device
    **Answer: c)**

4.  **What is the purpose of sensor fusion?**
    *   a) To reduce the cost of sensors.
    *   b) To combine data from multiple sensors to improve accuracy and robustness.
    *   c) To simplify the control algorithms.
    *   d) To decrease the power consumption of the robot.
    **Answer: b)**

5.  **Which of the following is NOT a characteristic to consider when selecting a sensor?**
    *   a) Accuracy
    *   b) Color
    *   c) Resolution
    *   d) Drift
    **Answer: b)**
```