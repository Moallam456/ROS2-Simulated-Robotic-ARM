/*
 * ESP32 MoveIt Hardware Interface
 * 
 * Purpose: Connects ROS2 MoveIt motion planner to 6 physical servo motors
 * Communication: micro-ROS over Serial/WiFi
 * 
 * Data Flow:
 *   MoveIt → action_to_topic_bridge.py → /joint_states topic → 
 *   micro_ros_agent → ESP32 (this code) → 6 Servos
 * 
 * Features:
 *   - Auto-reconnect if connection drops
 *   - Pre-allocated memory (no heap fragmentation)
 *   - Joint inversion for reversed hardware (joint_5, joint_7)
 *   - LED status indicator
 */

/////////////////////
/// For Micro ROS ///
/////////////////////
#include <micro_ros_arduino.h>
#include <stdio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

#include <sensor_msgs/msg/joint_state.h>

/*
 * ESP32 Servo Library - Direct PWM control
 */
#include <ESP32Servo.h>

/* ===== Servo Pin Definitions ===== */
#define SERVO1_PIN 13
#define SERVO2_PIN 14
#define SERVO3_PIN 27
#define SERVO4_PIN 26
#define SERVO5_PIN 25
#define SERVO6_PIN 33

Servo servos[6];

/* ===== Servo Calibration ===== */
// Standard servos: 1000µs (0°) to 2000µs (180°)
// Our MG996R servos: Calibrated to extended range for full motion
// These values were measured/tested for your specific hardware
// PWM Signal at 50Hz: |<--pulse width-->|_____________| (20ms period)
const int SERVO_MIN_US = 439;   // 0° pulse width in microseconds
const int SERVO_MAX_US = 2440;  // 180° pulse width in microseconds

#define LED_PIN_TEST 2   // SAFE ESP32 LED PIN

/* ===== Reconnect helper ===== */
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static int64_t last = 0; \
  if (uxr_millis() - last > MS) { X; last = uxr_millis(); } \
} while (0)

/* ===== State Machine ===== */
// Handles connection lifecycle with auto-reconnect
// Flow: WAITING_AGENT → AGENT_AVAILABLE → AGENT_CONNECTED → (if lost) → AGENT_DISCONNECTED → WAITING_AGENT
enum states {
  WAITING_AGENT,       // Pinging micro-ROS agent every 500ms
  AGENT_AVAILABLE,     // Agent found, creating ROS node & subscription
  AGENT_CONNECTED,     // Fully connected, processing /joint_states messages
  AGENT_DISCONNECTED   // Connection lost, cleaning up ROS entities
} state;

/* ===== ROS Objects ===== */
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;
rcl_allocator_t allocator;
rcl_subscription_t joint_sub;

sensor_msgs__msg__JointState joint_state_msg;

// Pre-allocated buffers 
static const size_t JOINTS = 10;
double pos_buf[JOINTS];
double vel_buf[JOINTS];
double eff_buf[JOINTS];
char name0[16], name1[16], name2[16], name3[16], name4[16], name5[16];
char name6[16], name7[16], name8[16], name9[16];
rosidl_runtime_c__String name_str[JOINTS];

void init_jointstate_message() {
  joint_state_msg.name.data = name_str;
  joint_state_msg.name.size = JOINTS;
  joint_state_msg.name.capacity = JOINTS;

  joint_state_msg.position.data = pos_buf;
  joint_state_msg.position.size = JOINTS;
  joint_state_msg.position.capacity = JOINTS;

  joint_state_msg.velocity.data = vel_buf;
  joint_state_msg.velocity.size = JOINTS;
  joint_state_msg.velocity.capacity = JOINTS;

  joint_state_msg.effort.data = eff_buf;
  joint_state_msg.effort.size = JOINTS;
  joint_state_msg.effort.capacity = JOINTS;

  char* bufs[JOINTS] = {name0, name1, name2, name3, name4, name5, name6, name7, name8, name9};

  for (size_t i = 0; i < JOINTS; i++) {
    name_str[i].data = bufs[i];
    name_str[i].capacity = 16;
    name_str[i].size = 0;
    name_str[i].data[0] = '\0';
  }
}

/* ===== Utility Functions ===== */
// Convert radians (ROS2 standard) to degrees (servo standard)
// Example: 1.57 rad × (180/π) = 90°
double rad2deg(double rad) {
  return rad * 180.0 / M_PI;
}

// Safely set servo angle with bounds checking
// Prevents sending invalid angles that could damage servo gears
void setAngle(uint8_t servo_index, float angle) {
  angle = constrain(angle, 0, 180);
  if (servo_index < 6) {
    servos[servo_index].write((int)angle);
  }
}

/* ===== Joint State Callback ===== */
// Helper function: Find joint index by name in message
// Why needed? Joint order is NOT guaranteed in /joint_states messages
// Example: ['joint_3', 'joint_1', 'joint_5'] requires name-based lookup
static int find_joint(sensor_msgs__msg__JointState *js, const char *target) {
  for (size_t i = 0; i < js->name.size; i++) {
    const char *s = js->name.data[i].data;
    if (s && strcmp(s, target) == 0) return (int)i;
  }
  return -1;  // Joint not found in message
}

// MAIN CALLBACK: Triggered when /joint_states message arrives from ROS2
// Processes target positions and moves servos accordingly
void joint_callback(const void * msgin) {
  sensor_msgs__msg__JointState * msg = (sensor_msgs__msg__JointState *)msgin;
  
  // Step 1: Find each joint's index in the message by name
  // Message format: name=['joint_2','joint_1'], position=[1.57, 0.5]
  int i1 = find_joint(msg, "joint_1");  // Base rotation
  int i2 = find_joint(msg, "joint_2");  // Shoulder
  int i3 = find_joint(msg, "joint_3");  // Elbow
  int i4 = find_joint(msg, "joint_4");  // Wrist pitch
  int i5 = find_joint(msg, "joint_5");  // Wrist roll (INVERTED)
  int i7 = find_joint(msg, "joint_7");  // Gripper (INVERTED)
  
  // Step 2: Process each joint with safety checks
  // Map: joint_1→servos[0], joint_2→servos[1], ..., joint_5→servos[4], joint_7→servos[5]
  
  // Joint 1: Base rotation (servo[0])
  if (i1 >= 0 && (size_t)i1 < msg->position.size) {
    double rad = msg->position.data[i1];  // Get position in radians
    // Safety checks: (1) Not NaN, (2) Within reasonable range (-360° to 360°)
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);        // Convert: 1.57 rad → 90°
      deg = constrain(deg, 0, 180);       // Clamp to servo range
      servos[0].write(deg);                // Send PWM signal (439-2440µs)
    }
  }
  
  // Joint 2: Shoulder (servo[1])
  if (i2 >= 0 && (size_t)i2 < msg->position.size) {
    double rad = msg->position.data[i2];
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);
      deg = constrain(deg, 0, 180);
      servos[1].write(deg);
    }
  }
  
  // Joint 3: Elbow (servo[2])
  if (i3 >= 0 && (size_t)i3 < msg->position.size) {
    double rad = msg->position.data[i3];
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);
      deg = constrain(deg, 0, 180);
      servos[2].write(deg);
    }
  }
  
  // Joint 4: Wrist pitch (servo[3])
  if (i4 >= 0 && (size_t)i4 < msg->position.size) {
    double rad = msg->position.data[i4];
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);
      deg = constrain(deg, 0, 180);
      servos[3].write(deg);
    }
  }
  
  // Joint 5: Wrist roll (servo[4]) - INVERTED
  // Hardware mounted backwards → Software fix: 0° becomes 180°, 90° stays 90°
  if (i5 >= 0 && (size_t)i5 < msg->position.size) {
    double rad = msg->position.data[i5];
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);
      deg = constrain(deg, 0, 180);
      servos[4].write(180 - deg);  // Inversion: ROS 30° → Servo 150°
    }
  }
  
  // Joint 7: Gripper (servo[5]) - INVERTED
  // Hardware mounted backwards → Software fix mirrors the angle
  if (i7 >= 0 && (size_t)i7 < msg->position.size) {
    double rad = msg->position.data[i7];
    if (!isnan(rad) && rad >= -2*M_PI && rad <= 2*M_PI) {
      int deg = (int)rad2deg(rad);
      deg = constrain(deg, 0, 180);
      servos[5].write(180 - deg);  // Inversion: Makes ROS "home" = physical "home"
    }
  }
}

/* ===== Create ROS Entities ===== */
// Called once when connection is established
// Creates: ROS node, subscription to /joint_states, executor (message processor)
bool create_entities() {
  allocator = rcl_get_default_allocator();

  // Step 1: Initialize ROS support (like opening a "ROS session")
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) {
    return false;
  }
  
  // Step 2: Create ROS node (named entity in ROS graph)
  if (rclc_node_init_default(&node, "esp32_moveit_node", "", &support) != RCL_RET_OK) {
    return false;
  }

  // Step 3: Create subscription to /joint_states topic
  if (rclc_subscription_init_default(
    &joint_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/joint_states"
  ) != RCL_RET_OK) {
    return false;
  }

  // Step 4: Create executor (message processor, checks subscription queue)
  if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) {
    return false;
  }
  
  // Step 5: Initialize pre-allocated message buffers
  init_jointstate_message();
  
  // Step 6: Register joint_callback() to be called on new messages
  if (rclc_executor_add_subscription(
    &executor,
    &joint_sub,
    &joint_state_msg,
    &joint_callback,
    ON_NEW_DATA
  ) != RCL_RET_OK) {
    return false;
  }

  return true;
}

/* ===== Destroy ROS Entities ===== */
// Called when connection is lost - cleans up resources gracefully
void destroy_entities() {
  rmw_context_t * rmw_context =
    rcl_context_get_rmw_context(&support.context);
  rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  rclc_executor_fini(&executor);
  rcl_subscription_fini(&joint_sub, &node);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

/* ===== Setup ===== */
// Runs once at power-on
void setup() {
  // Initialize micro-ROS transport (Serial USB or WiFi)
  set_microros_transports();

  // Setup LED status indicator
  pinMode(LED_PIN_TEST, OUTPUT);
  digitalWrite(LED_PIN_TEST, LOW);

  // Attach servos to GPIO pins with calibrated PWM limits (439-2440µs)
  // Uses ESP32 LEDC hardware PWM (50Hz frequency)
  servos[0].attach(SERVO1_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_1
  servos[1].attach(SERVO2_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_2
  servos[2].attach(SERVO3_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_3
  servos[3].attach(SERVO4_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_4
  servos[4].attach(SERVO5_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_5
  servos[5].attach(SERVO6_PIN, SERVO_MIN_US, SERVO_MAX_US);  // joint_7
  
  delay(100);  // Let hardware stabilize

  state = WAITING_AGENT;  // Start in waiting state
}

/* ===== Main Loop ===== */
// Runs continuously - handles state machine and message processing
// Execution time: ~3-8ms per loop (~125-330 Hz)
void loop() {
  switch (state) {

    case WAITING_AGENT:  // Trying to connect to micro-ROS agent
      digitalWrite(LED_PIN_TEST, LOW);  // LED OFF while waiting
      // Ping micro-ROS agent every 500ms (non-blocking)
      EXECUTE_EVERY_N_MS(500,
        state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK)
              ? AGENT_AVAILABLE : WAITING_AGENT;
      );
      break;

    case AGENT_AVAILABLE:  // Agent found, creating ROS entities
      state = create_entities() ? AGENT_CONNECTED : WAITING_AGENT;
      if (state == WAITING_AGENT) destroy_entities();  // Failed, clean up
      break;

    case AGENT_CONNECTED:  // Fully operational!
      // Ping every 100ms to detect disconnection
      EXECUTE_EVERY_N_MS(100,
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK)
          state = AGENT_DISCONNECTED;
      );
      if (state == AGENT_CONNECTED) {
        // Process incoming messages for up to 5ms (non-blocking)
        // Calls joint_callback() if /joint_states message arrives
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      }
      break;

    case AGENT_DISCONNECTED:  // Connection lost, clean up and retry
      destroy_entities();
      state = WAITING_AGENT;  // Auto-reconnect
      break;
  }
  
  // LED Status Indicator:
  // - Solid ON: Connected to ROS2, ready to receive commands
  // - OFF: Disconnected or waiting for agent
  if (state == AGENT_CONNECTED) {
    digitalWrite(LED_PIN_TEST, HIGH);
  } else {
    digitalWrite(LED_PIN_TEST, LOW);
  }
}