#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>
#include "QuadEncoder.h"

// Motor driver PWM and DIR pins
#define PWM_PIN_MOTOR1 23
#define DIR_PIN_MOTOR1 22
#define PWM_PIN_MOTOR2 19
#define DIR_PIN_MOTOR2 18

QuadEncoder myEnc1(1, 0, 1, 0); // Left motor
QuadEncoder myEnc2(2, 3, 2, 3); // Right motor

// Constants
const float GEAR_RATIO = 49.0;
const int ENCODER_RESOLUTION = 480;
const float Kp = 0.289109;
const float Ki = 5.782181;
const int CONTROL_INTERVAL_MS = 100;
const int DEAD_PWM = 10; // Below this, motors stop

long old_position1 = 0, old_position2 = 0;
float integral1 = 0, integral2 = 0;
float target_rpm1 = 0.0, target_rpm2 = 0.0;
unsigned long lastControlTime = 0;

// ROS
rcl_subscription_t cmd_vel_sub;
geometry_msgs__msg__Twist cmd_vel_msg;

rcl_publisher_t left_rpm_pub;
rcl_publisher_t right_rpm_pub;
std_msgs__msg__Float32 left_rpm_msg;
std_msgs__msg__Float32 right_rpm_msg;

rclc_executor_t executor;
rcl_node_t node;
rcl_allocator_t allocator;
rclc_support_t support;

void setMotorPWM(float pwm, int motor) {
  int pwm_val = constrain(abs(pwm), 0, 255);
  bool direction = (pwm >= 0);

  if (pwm_val < DEAD_PWM) pwm_val = 0;

  if (motor == 1) {
    digitalWrite(DIR_PIN_MOTOR1, direction ? LOW : HIGH);
    analogWrite(PWM_PIN_MOTOR1, pwm_val);
  } else if (motor == 2) {
    digitalWrite(DIR_PIN_MOTOR2, direction ? LOW : HIGH);
    analogWrite(PWM_PIN_MOTOR2, pwm_val);
  }
}

void cmd_vel_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;

  float linear = msg->linear.x;
  float angular = msg->angular.z;

  target_rpm1 = (linear - angular) * 50; // Left
  target_rpm2 = (linear + angular) * 50; // Right

  target_rpm1 = constrain(target_rpm1, -50, 50);
  target_rpm2 = constrain(target_rpm2, -50, 50);

}

void setup() {
  Serial.begin(115200);
  while (!Serial);

  myEnc1.setInitConfig(); myEnc1.init();
  myEnc2.setInitConfig(); myEnc2.init();

  pinMode(PWM_PIN_MOTOR1, OUTPUT);
  pinMode(DIR_PIN_MOTOR1, OUTPUT);
  pinMode(PWM_PIN_MOTOR2, OUTPUT);
  pinMode(DIR_PIN_MOTOR2, OUTPUT);

  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "pid_motor_node", "", &support);

  rclc_subscription_init_default(
    &cmd_vel_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "/cmd_vel");

  rclc_publisher_init_default(
    &left_rpm_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "/left_rpm");

  rclc_publisher_init_default(
    &right_rpm_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "/right_rpm");

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA);

  old_position1 = myEnc1.read();
  old_position2 = myEnc2.read();
  lastControlTime = millis();

  Serial.println("Bidirectional PI motor control with STOP fix ready.");
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  delay(10);

  unsigned long now = millis();
  if (now - lastControlTime >= CONTROL_INTERVAL_MS) {
    lastControlTime = now;

    // ❗ HARD STOP: If both targets are zero
    if (target_rpm1 == 0 && target_rpm2 == 0) {
      analogWrite(PWM_PIN_MOTOR1, 0);
      analogWrite(PWM_PIN_MOTOR2, 0);
      integral1 = 0;
      integral2 = 0;
      return;
    }

    long new_pos1 = myEnc1.read();
    long new_pos2 = myEnc2.read();

    long delta1 = new_pos1 - old_position1;
    long delta2 = new_pos2 - old_position2;

    old_position1 = new_pos1;
    old_position2 = new_pos2;

    float rpm1 = ((delta1 * 60.0) / ENCODER_RESOLUTION / GEAR_RATIO) * (1000.0 / CONTROL_INTERVAL_MS);
    float rpm2 = ((delta2 * 60.0) / ENCODER_RESOLUTION / GEAR_RATIO) * (1000.0 / CONTROL_INTERVAL_MS);

    // PI Control - Left Motor
    float error1 = target_rpm1 - rpm1;
    integral1 += error1 * (CONTROL_INTERVAL_MS / 1000.0);
    integral1 = constrain(integral1, -50, 50);
    float pwm1 = Kp * error1 + Ki * integral1;

    // PI Control - Right Motor
    float error2 = target_rpm2 - rpm2;
    integral2 += error2 * (CONTROL_INTERVAL_MS / 1000.0);
    integral2 = constrain(integral2, -50, 50);
    float pwm2 = Kp * error2 + Ki * integral2;

    // Apply PWM
    setMotorPWM(pwm1, 1);
    setMotorPWM(pwm2, 2);

    // Publish RPMs
    left_rpm_msg.data = rpm1;
    right_rpm_msg.data = rpm2;
    rcl_publish(&left_rpm_pub, &left_rpm_msg, NULL);
    rcl_publish(&right_rpm_pub, &right_rpm_msg, NULL);

    // Debug
    Serial.print("TgtL: "); Serial.print(target_rpm1, 1);
    Serial.print(" | RPM1: "); Serial.print(rpm1, 1);
    Serial.print(" | PWM1: "); Serial.print((int)pwm1);
    Serial.print(" || TgtR: "); Serial.print(target_rpm2, 1);
    Serial.print(" | RPM2: "); Serial.print(rpm2, 1);
    Serial.print(" | PWM2: "); Serial.println((int)pwm2);
  }
}
