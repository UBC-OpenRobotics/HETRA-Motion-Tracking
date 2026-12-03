#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>

namespace {
constexpr uint8_t IMU_ADDRESS = 0x68;  // AD0 tied to GND
constexpr uint8_t ACCEL_DATA_REGISTER = 0x3B;
constexpr unsigned long SAMPLE_PERIOD_MS = 100;
constexpr unsigned long AGENT_CHECK_PERIOD_MS = 1000;
constexpr float ACCEL_SCALE = 9.80665f / 16384.0f;  // +/-2 g to m/s^2
constexpr float GYRO_SCALE = DEG_TO_RAD / 131.0f;   // +/-250 deg/s to rad/s

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t publisher;
sensor_msgs__msg__Imu message{};
char frame_id[] = "glove_imu";
bool imu_ready = false;
bool agent_connected = false;
unsigned long last_agent_check = 0;

bool writeRegister(uint8_t address, uint8_t value) {
  Wire.beginTransmission(IMU_ADDRESS);
  Wire.write(address);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool initializeImu() {
  if (!writeRegister(0x6B, 0x00)) {  // Wake the IMU
    return false;
  }
  delay(100);
  return writeRegister(0x1B, 0x00) && writeRegister(0x1C, 0x00);
}

bool readImu() {
  Wire.beginTransmission(IMU_ADDRESS);
  Wire.write(ACCEL_DATA_REGISTER);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(IMU_ADDRESS, static_cast<size_t>(14), true) != 14) {
    return false;
  }

  int16_t values[7];
  for (auto &value : values) {
    const uint16_t high = Wire.read();
    const uint16_t low = Wire.read();
    value = static_cast<int16_t>((high << 8) | low);
  }

  message.linear_acceleration.x = values[0] * ACCEL_SCALE;
  message.linear_acceleration.y = values[1] * ACCEL_SCALE;
  message.linear_acceleration.z = values[2] * ACCEL_SCALE;
  // values[3] holds the temperature.
  message.angular_velocity.x = values[4] * GYRO_SCALE;
  message.angular_velocity.y = values[5] * GYRO_SCALE;
  message.angular_velocity.z = values[6] * GYRO_SCALE;
  return true;
}

void clearCleanupError(rcl_ret_t result) {
  if (result != RCL_RET_OK) {
    rcl_reset_error();
  }
}

void disconnectAgent() {
  rmw_uros_set_context_entity_destroy_session_timeout(
      rcl_context_get_rmw_context(&support.context), 0);
  clearCleanupError(rcl_publisher_fini(&publisher, &node));
  clearCleanupError(rcl_node_fini(&node));
  clearCleanupError(rclc_support_fini(&support));
  agent_connected = false;
}

bool connectAgent() {
  allocator = rcl_get_default_allocator();
  node = rcl_get_zero_initialized_node();
  publisher = rcl_get_zero_initialized_publisher();
  if (rclc_support_init(&support, 0, nullptr, &allocator) != RCL_RET_OK) {
    rcl_reset_error();
    return false;
  }

  if (rclc_node_init_default(&node, "wrist_imu", "", &support) != RCL_RET_OK) {
    rcl_reset_error();
    clearCleanupError(rclc_support_fini(&support));
    return false;
  }

  if (rclc_publisher_init_best_effort(
          &publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
          "/imu/data") != RCL_RET_OK) {
    rcl_reset_error();
    clearCleanupError(rcl_node_fini(&node));
    clearCleanupError(rclc_support_fini(&support));
    return false;
  }

  if (rmw_uros_sync_session(250) != RMW_RET_OK) {
    disconnectAgent();
    return false;
  }
  return true;
}
}  // namespace

void setup() {
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
  Wire.begin(21, 22);  // SDA, SCL
  Wire.setClock(100000);

  message.header.frame_id.data = frame_id;
  message.header.frame_id.size = sizeof(frame_id) - 1;
  message.header.frame_id.capacity = sizeof(frame_id);
  message.orientation.w = 1.0;
  message.orientation_covariance[0] = -1.0;  // No orientation estimate
}

void loop() {
  const unsigned long cycle_start = millis();
  if (!imu_ready) {
    imu_ready = initializeImu();
    if (!imu_ready) {
      delay(AGENT_CHECK_PERIOD_MS);
      return;
    }
  }

  if (!agent_connected) {
    agent_connected = rmw_uros_ping_agent(100, 1) == RMW_RET_OK && connectAgent();
    last_agent_check = millis();
    if (!agent_connected) {
      delay(AGENT_CHECK_PERIOD_MS);
      return;
    }
  }

  if (millis() - last_agent_check >= AGENT_CHECK_PERIOD_MS) {
    last_agent_check = millis();
    if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
      disconnectAgent();
      return;
    }
  }

  if (readImu()) {
    constexpr int64_t NANOS_PER_SECOND = 1000000000;
    const int64_t stamp = rmw_uros_epoch_nanos();
    message.header.stamp.sec = stamp / NANOS_PER_SECOND;
    message.header.stamp.nanosec = stamp % NANOS_PER_SECOND;
    if (rcl_publish(&publisher, &message, nullptr) != RCL_RET_OK) {
      rcl_reset_error();
      disconnectAgent();
    }
  } else {
    imu_ready = false;
  }
  const unsigned long elapsed = millis() - cycle_start;
  if (elapsed < SAMPLE_PERIOD_MS) {
    delay(SAMPLE_PERIOD_MS - elapsed);
  }
}
