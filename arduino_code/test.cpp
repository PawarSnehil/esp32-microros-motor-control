/* Motor controller using micro_ros serial with Joint States (ESP32) */
#include <Arduino.h>
#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>
#include <odometry.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/vector3.h>
#include <sensor_msgs/msg/joint_state.h>   // NEW: Joint state message

#define UCLIENT_PROFILE_CUSTOM_TRANSPORT 1
#define UCLIENT_PROFILE_DISCOVERY 0
#define UCLIENT_PROFILE_STREAM_FRAMING 1

// Increase middleware buffer size (default ~2KB)
#define RMW_UXRCE_TRANSPORT_MTU 2048
#define UXR_CONFIG_SERIAL_TRANSPORT_MTU 2048
#define UXR_CONFIG_UDP_TRANSPORT_MTU 2048

// pin declaration
// Left wheel
int8_t L_FORW = 26;
int8_t L_BACK = 27;
int8_t L_enablePin = 25;
int8_t L_encoderPin1 = 18;  // Encoder output must be connected to interrupt-capable pin
int8_t L_encoderPin2 = 21;
// Right wheel
int8_t R_FORW = 33;
int8_t R_BACK = 32;
int8_t R_enablePin = 5;
int8_t R_encoderPin1 = 23;  // Encoder output must be connected to interrupt-capable pin
int8_t R_encoderPin2 = 15;

// parameters of the robot
float wheels_y_distance_ = 0.1;
float wheel_radius = 0.02;
float wheel_circumference_ = 2 * 3.14159265 * wheel_radius;

// encoder ticks per revolution
int tickPerRevolution_LW = 1055;
int tickPerRevolution_RW = 1055;
int threshold = 0;

// pid constants left wheel
float kp_l = 1.8;
float ki_l = 5;
float kd_l = 0.1;
// pid constants right wheel
float kp_r = 2.25;
float ki_r = 5;
float kd_r = 0.1;

// pwm parameters (v3.x uses ledcAttach(pin, freq, resolution))
const int pwmFreq = 5000;       // chosen PWM frequency (Hz)
const int pwmResolution = 8;    // 8-bit resolution (0..255)

// ROS / micro-ROS globals
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t odom_publisher;
std_msgs__msg__Int32 encodervalue_l;
std_msgs__msg__Int32 encodervalue_r;
nav_msgs__msg__Odometry odom_msg;

// NEW: Joint state publisher and message
rcl_publisher_t joint_state_publisher;
sensor_msgs__msg__JointState joint_state_msg;

rcl_timer_t timer;
rcl_timer_t ControlTimer;
unsigned long long time_offset = 0;
unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;
Odometry odometry;

// MotorController class
class MotorController {
public:
  int8_t Forward;
  int8_t Backward;
  int8_t Enable;
  int8_t EncoderPinA;
  int8_t EncoderPinB;
  std_msgs__msg__Int32 EncoderCount;
  volatile long CurrentPosition = 0;
  volatile long PreviousPosition = 0;
  volatile long CurrentTime = 0;
  volatile long PreviousTime = 0;
  volatile long CurrentTimeforError = 0;
  volatile long PreviousTimeForError = 0;
  float rpmFilt = 0;
  float eintegral = 0;
  float ederivative = 0;
  float rpmPrev = 0;
  float kp = 0;
  float ki = 0;
  float kd = 0;
  float error = 0;
  float previousError = 0;
  int tick = 1;

  MotorController(int8_t ForwardPin, int8_t BackwardPin, int8_t EnablePin, int8_t EncoderA, int8_t EncoderB, int tickPerRevolution) {
    this->Forward = ForwardPin;
    this->Backward = BackwardPin;
    this->Enable = EnablePin;
    this->EncoderPinA = EncoderA;
    this->EncoderPinB = EncoderB;
    this->tick = tickPerRevolution;

    pinMode(Forward, OUTPUT);
    pinMode(Backward, OUTPUT);
    pinMode(EnablePin, OUTPUT);
    pinMode(EncoderPinA, INPUT);
    pinMode(EncoderPinB, INPUT);

    // initialize encoder message
    EncoderCount.data = 0;
    CurrentPosition = 0;
    PreviousPosition = 0;
    PreviousTime = millis();
    PreviousTimeForError = millis();
  }

  // init PID constants
  void initPID(float proportionalGain, float integralGain, float derivativeGain) {
    kp = proportionalGain;
    ki = integralGain;
    kd = derivativeGain;
  }

  // return rpm using encoder ticks
  float getRpm() {
    CurrentPosition = EncoderCount.data;
    CurrentTime = millis();
    float delta1 = ((float)CurrentTime - PreviousTime) / 1000.0f; // seconds
    if (delta1 <= 0.0f) delta1 = 1e-3f;
    float velocity = ((float)CurrentPosition - PreviousPosition) / delta1; // ticks/sec
    float rpm = (velocity / (float)tick) * 60.0f;
    // apply simple filter (keep using class rpmPrev)
    rpmFilt = 0.854f * rpmFilt + 0.0728f * rpm + 0.0728f * rpmPrev;
    rpmPrev = rpm; // store for next iteration
    PreviousPosition = CurrentPosition;
    PreviousTime = CurrentTime;
    return rpmFilt;
  }

  // PID controller
  float pid(float setpoint, float feedback) {
    CurrentTimeforError = millis();
    float delta2 = ((float)CurrentTimeforError - PreviousTimeForError) / 1000.0f;
    if (delta2 <= 0.0f) delta2 = 1e-3f;
    error = setpoint - feedback;
    eintegral = eintegral + (error * delta2);
    ederivative = (error - previousError) / delta2;
    float control_signal = (kp * error) + (ki * eintegral) + (kd * ederivative);

    previousError = error;
    PreviousTimeForError = CurrentTimeforError;
    return control_signal;
  }

  // Move the wheel by writing PWM to the Enable pin (v3.x LEDC API uses pin-based ledcWrite)
  void moveBase(float ActuatingSignal, int threshold) {
    if (ActuatingSignal > 0) {
      digitalWrite(Forward, HIGH);
      digitalWrite(Backward, LOW);
    } else {
      digitalWrite(Forward, LOW);
      digitalWrite(Backward, HIGH);
    }
    int pwm = threshold + (int)fabs(ActuatingSignal);
    if (pwm > 255) pwm = 255;
    if (pwm < 0) pwm = 0;
    // write pwm using pin (v3.x)
    ledcWrite(Enable, pwm);
  }

  void stop() {
    digitalWrite(Forward, LOW);
    digitalWrite(Backward, LOW);
    ledcWrite(Enable, 0);
  }
};

// instantiate wheels
MotorController leftWheel(L_FORW, L_BACK, L_enablePin, L_encoderPin1, L_encoderPin2, tickPerRevolution_LW);
MotorController rightWheel(R_FORW, R_BACK, R_enablePin, R_encoderPin1, R_encoderPin2, tickPerRevolution_RW);

#define LED_PIN 2
#define RCCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { error_loop(); } \
  }
#define RCSOFTCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { error_loop(); } \
  }

void error_loop() {
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

// forward declarations for ISR and callbacks used below
void updateEncoderL();
void updateEncoderR();
void subscription_callback(const void* msgin);
void MotorControll_callback(rcl_timer_t* timer, int64_t last_call_time);
void publishData();
struct timespec getTime();
void syncTime();

void setup() {
  // initialize serial if needed
  Serial.begin(115200);

  // initialize the pid constants
  leftWheel.initPID(kp_l, ki_l, kd_l);
  rightWheel.initPID(kp_r, ki_r, kd_r);

  // initialize interrupt functions for counting the encoder tick values
  // ensure these pins support external interrupts on your board
  attachInterrupt(digitalPinToInterrupt(leftWheel.EncoderPinB), updateEncoderL, RISING);
  attachInterrupt(digitalPinToInterrupt(rightWheel.EncoderPinA), updateEncoderR, RISING);

  // --- PWM setup for ESP32 core v3.x: use ledcAttach(pin, freq, resolution)
  ledcAttach(leftWheel.Enable, pwmFreq, pwmResolution);
  ledcAttach(rightWheel.Enable, pwmFreq, pwmResolution);

  // initialize micro-ROS transport
  set_microros_transports();

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);
  delay(2000);

  allocator = rcl_get_default_allocator();

  // create init_options and support
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_esp32_node", "", &support));

  // create subscriber for cmd_vel topic
  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel"));

  // create an odometry publisher
  RCCHECK(rclc_publisher_init_default(
    &odom_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
    "odom/unfiltered"));

  // NEW: create joint state publisher
  RCCHECK(rclc_publisher_init_default(
    &joint_state_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "joint_states"));

  // NEW: allocate memory for joint state message
  joint_state_msg.name.capacity = 2;
  joint_state_msg.name.size = 2;
  joint_state_msg.name.data = (rosidl_runtime_c__String*) malloc(2 * sizeof(rosidl_runtime_c__String));
  rosidl_runtime_c__String__assign(&joint_state_msg.name.data[0], "left_wheel_joint");
  rosidl_runtime_c__String__assign(&joint_state_msg.name.data[1], "right_wheel_joint");

  joint_state_msg.position.capacity = 2;
  joint_state_msg.position.size = 2;
  joint_state_msg.position.data = (double*) malloc(2 * sizeof(double));

  // timer function for controlling the motor base
  const unsigned int samplingT = 20; // milliseconds
  RCCHECK(rclc_timer_init_default(
    &ControlTimer,
    &support,
    RCL_MS_TO_NS(samplingT),
    MotorControll_callback));

  // create executor and add subscription & timer
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg, &subscription_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &ControlTimer));
}

void loop() {
  delay(100);
  RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}

void subscription_callback(const void* msgin) {
  // copy received message into local msg
  const geometry_msgs__msg__Twist* in = (const geometry_msgs__msg__Twist*)msgin;
  msg = *in;
  prev_cmd_time = millis();
}

// Motor control timer callback
void MotorControll_callback(rcl_timer_t* timer, int64_t last_call_time) {
  (void)timer;
  (void)last_call_time;

  float linearVelocity = msg.linear.x;
  float angularVelocity = msg.angular.z;

  // convert cmd_vel to wheel setpoints (these scale factors may need tuning)
  float vL = (linearVelocity - (angularVelocity * 1.0f / 2.0f)) * 20.0f;
  float vR = (linearVelocity + (angularVelocity * 1.0f / 2.0f)) * 20.0f;

  // current wheel rpm
  float currentRpmL = leftWheel.getRpm();
  float currentRpmR = rightWheel.getRpm();

  // pid compute
  float actuating_signal_LW = leftWheel.pid(vL, currentRpmL);
  float actuating_signal_RW = rightWheel.pid(vR, currentRpmR);

  if ((vL == 0) && (vR == 0)) {
    leftWheel.stop();
    rightWheel.stop();
    actuating_signal_LW = 0;
    actuating_signal_RW = 0;
  } else {
    rightWheel.moveBase(actuating_signal_RW, threshold);
    leftWheel.moveBase(actuating_signal_LW, threshold);
  }

  // odometry computation
  float average_rps_x = ((float)(currentRpmL + currentRpmR) / 2.0f) / 60.0f;  // revolutions per second
  float linear_x = average_rps_x * wheel_circumference_;                    // m/s
  float average_rps_a = ((float)(-currentRpmL + currentRpmR) / 2.0f) / 60.0f;
  float angular_z = (average_rps_a * wheel_circumference_) / (wheels_y_distance_ / 2.0f);  // rad/s
  float linear_y = 0;
  unsigned long now = millis();
  float vel_dt = (now - prev_odom_update) / 1000.0f;
  prev_odom_update = now;
  odometry.update(
    vel_dt,
    linear_x,
    linear_y,
    angular_z);
  publishData();
}

// interrupt function for left wheel encoder.
void updateEncoderL() {
  if (digitalRead(leftWheel.EncoderPinB) > digitalRead(leftWheel.EncoderPinA))
    leftWheel.EncoderCount.data++;
  else
    leftWheel.EncoderCount.data--;
  encodervalue_l = leftWheel.EncoderCount;
}

// interrupt function for right wheel encoder
void updateEncoderR() {
  if (digitalRead(rightWheel.EncoderPinA) > digitalRead(rightWheel.EncoderPinB))
    rightWheel.EncoderCount.data++;
  else
    rightWheel.EncoderCount.data--;
  encodervalue_r = rightWheel.EncoderCount;
}

// MODIFIED: publish both odom and joint states
void publishData() {
  // publish odometry
  odom_msg = odometry.getData();
  struct timespec time_stamp = getTime();
  odom_msg.header.stamp.sec = time_stamp.tv_sec;
  odom_msg.header.stamp.nanosec = time_stamp.tv_nsec;
  RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL));

  // NEW: publish joint states
  joint_state_msg.header.stamp.sec = time_stamp.tv_sec;
  joint_state_msg.header.stamp.nanosec = time_stamp.tv_nsec;

  // Calculate wheel positions in radians from encoder counts
  double left_pos = (2.0 * M_PI * (double)leftWheel.EncoderCount.data) / tickPerRevolution_LW;
  double right_pos = (2.0 * M_PI * (double)rightWheel.EncoderCount.data) / tickPerRevolution_RW;

  joint_state_msg.position.data[0] = left_pos;
  joint_state_msg.position.data[1] = right_pos;

  RCSOFTCHECK(rcl_publish(&joint_state_publisher, &joint_state_msg, NULL));
}

void syncTime() {
  unsigned long now = millis();
  RCCHECK(rmw_uros_sync_session(10));
  unsigned long long ros_time_ms = rmw_uros_epoch_millis();
  time_offset = ros_time_ms - now;
}

struct timespec getTime() {
  struct timespec tp = { 0 };
  unsigned long long now = millis() + time_offset;
  tp.tv_sec = now / 1000;
  tp.tv_nsec = (now % 1000) * 1000000;
  return tp;
}