/*
 * Drowsy-driver car - ESP32 micro-ROS firmware (ROS 2 Jazzy)
 *
 *   node  /esp32_car
 *   sub   /motors/pwm    std_msgs/Int16MultiArray  [left, right]  -255..255  (from motor_mixer)
 *   sub   /car/blinker   std_msgs/String           off | left | right | hazard
 *   sub   /car/alarm     std_msgs/Bool             buzzer on/off
 *   pub   /ultrasonic/left, /ultrasonic/right   sensor_msgs/Range (best effort, +inf = no echo)
 *
 * Laptop side:  ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
 *               ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888      (WiFi build)
 *               (hardware.launch.py starts it for you)
 * Pins: include/config.h (L298N 25/26/27 + 32/14/33, sonar TRIG/ECHO left 23/39 right 19/35, buzzer 4)
 * Safety: motors stop if /motors/pwm stops arriving for MOTOR_TIMEOUT_MS or the agent is lost.
 */
#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>

#include <std_msgs/msg/int16_multi_array.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/bool.h>
#include <sensor_msgs/msg/range.h>

#include "config.h"

#if defined(USE_WIFI)
#include <WiFi.h>
#endif

// ------------------------------------------------------------------ PWM helpers
// Arduino-ESP32 core 2.x uses channels, core 3.x uses pins.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmInit(uint8_t pin, uint8_t ch, uint32_t f) { (void)ch; ledcAttach(pin, f, PWM_BITS); }
static void pwmWrite(uint8_t pin, uint8_t ch, uint32_t d) { (void)ch; ledcWrite(pin, d); }
static void toneWrite(uint8_t pin, uint8_t ch, uint32_t f) { (void)ch; ledcWriteTone(pin, f); }
#else
static void pwmInit(uint8_t pin, uint8_t ch, uint32_t f) { ledcSetup(ch, f, PWM_BITS); ledcAttachPin(pin, ch); }
static void pwmWrite(uint8_t pin, uint8_t ch, uint32_t d) { (void)pin; ledcWrite(ch, d); }
static void toneWrite(uint8_t pin, uint8_t ch, uint32_t f) { (void)pin; ledcWriteTone(ch, f); }
#endif
#define CH_A 0
#define CH_B 1
#define CH_BUZ 2

// ------------------------------------------------------------------ hardware state
static volatile uint32_t echoStart[2] = {0, 0};
static volatile uint32_t echoDur[2] = {0, 0};
static volatile bool echoDone[2] = {false, false};
static volatile bool inEcho[2] = {false, false};
static const uint8_t TRIG[2] = {PIN_TRIG_L, PIN_TRIG_R};
static const uint8_t ECHO[2] = {PIN_ECHO_L, PIN_ECHO_R};
static uint8_t sonarCur = 0;
static uint32_t lastSonar = 0;
static uint32_t lastMotorCmd = 0;
static int blinkMode = 0;           // 0 off 1 left 2 right 3 hazard
static bool buzzerOn = false;

// The edge is checked against the pin level (and the echo state), so a stray edge does not
// restart or end a measurement. GPIO 36/39 get ~80 ns low glitches while WiFi/ADC power up
// (ESP32 errata 3.11); the pin is already back high when the ISR reads it, so they are ignored.
static inline void IRAM_ATTR echoEdge(uint8_t i, uint8_t pin) {
  bool high = digitalRead(pin);
  if (high && !inEcho[i]) { echoStart[i] = micros(); inEcho[i] = true; }
  else if (!high && inEcho[i]) { echoDur[i] = micros() - echoStart[i]; inEcho[i] = false; echoDone[i] = true; }
}
void IRAM_ATTR echoIsrL() { echoEdge(0, PIN_ECHO_L); }
void IRAM_ATTR echoIsrR() { echoEdge(1, PIN_ECHO_R); }

static void ledWrite(int pin, bool on) { if (pin >= 0) digitalWrite(pin, on); }

static void setMotor(uint8_t en, uint8_t ch, uint8_t a, uint8_t b, int pwm) {
  pwm = constrain(pwm, -255, 255);
  digitalWrite(a, pwm > 0 ? HIGH : LOW);
  digitalWrite(b, pwm < 0 ? HIGH : LOW);
  pwmWrite(en, ch, abs(pwm));
}
static void stopMotors() {
  setMotor(PIN_ENA, CH_A, PIN_IN1, PIN_IN2, 0);
  setMotor(PIN_ENB, CH_B, PIN_IN3, PIN_IN4, 0);
}

// ------------------------------------------------------------------ micro-ROS
enum AgentState { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED };
static AgentState state = WAITING_AGENT;

static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rclc_executor_t executor;
static rcl_subscription_t subMotors, subBlinker, subAlarm;
static rcl_publisher_t pubRange[2];

static std_msgs__msg__Int16MultiArray motorsMsg;
static int16_t motorsBuf[2];
static std_msgs__msg__String blinkerMsg;
static char blinkerBuf[16];
static std_msgs__msg__Bool alarmMsg;
static sensor_msgs__msg__Range rangeMsg[2];

#define RCCHECK(fn) { if ((fn) != RCL_RET_OK) return false; }
#define RCSOFT(fn) { rcl_ret_t _rc = (fn); (void)_rc; }   // result deliberately ignored
#define EVERY_MS(MS, X) do { static uint32_t _t = 0; if (millis() - _t >= (MS)) { _t = millis(); X; } } while (0)

static void onMotors(const void *msgin) {
  const auto *m = (const std_msgs__msg__Int16MultiArray *)msgin;
  if (m->data.size < 2) return;
  setMotor(PIN_ENA, CH_A, PIN_IN1, PIN_IN2, m->data.data[0]);
  setMotor(PIN_ENB, CH_B, PIN_IN3, PIN_IN4, m->data.data[1]);
  lastMotorCmd = millis();
}

static void onBlinker(const void *msgin) {
  const auto *m = (const std_msgs__msg__String *)msgin;
  const char *s = m->data.data;
  if (!s) return;
  if (!strncmp(s, "left", 4)) blinkMode = 1;
  else if (!strncmp(s, "right", 5)) blinkMode = 2;
  else if (!strncmp(s, "hazard", 6)) blinkMode = 3;
  else blinkMode = 0;
}

static void onAlarm(const void *msgin) {
  buzzerOn = ((const std_msgs__msg__Bool *)msgin)->data;
}

static bool createEntities() {
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_car", "", &support));

  RCCHECK(rclc_subscription_init_default(&subMotors, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int16MultiArray), "/motors/pwm"));
  RCCHECK(rclc_subscription_init_default(&subBlinker, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/car/blinker"));
  RCCHECK(rclc_subscription_init_default(&subAlarm, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/car/alarm"));
  RCCHECK(rclc_publisher_init_best_effort(&pubRange[0], &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/ultrasonic/left"));
  RCCHECK(rclc_publisher_init_best_effort(&pubRange[1], &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/ultrasonic/right"));

  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subMotors, &motorsMsg, &onMotors, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subBlinker, &blinkerMsg, &onBlinker, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subAlarm, &alarmMsg, &onAlarm, ON_NEW_DATA));

  rmw_uros_sync_session(1000);      // so Range stamps are in laptop (epoch) time
  return true;
}

static void destroyEntities() {
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  RCSOFT(rcl_subscription_fini(&subMotors, &node))
  RCSOFT(rcl_subscription_fini(&subBlinker, &node))
  RCSOFT(rcl_subscription_fini(&subAlarm, &node))
  RCSOFT(rcl_publisher_fini(&pubRange[0], &node))
  RCSOFT(rcl_publisher_fini(&pubRange[1], &node))
  RCSOFT(rclc_executor_fini(&executor))
  RCSOFT(rcl_node_fini(&node))
  RCSOFT(rclc_support_fini(&support))
}

static void initMessages() {
  // static buffers: micro-ROS does not allocate memory for incoming sequences/strings
  motorsMsg.data.data = motorsBuf;
  motorsMsg.data.capacity = 2;
  motorsMsg.data.size = 0;
  motorsMsg.layout.dim.data = NULL;
  motorsMsg.layout.dim.capacity = 0;
  motorsMsg.layout.dim.size = 0;
  blinkerMsg.data.data = blinkerBuf;
  blinkerMsg.data.capacity = sizeof(blinkerBuf);
  blinkerMsg.data.size = 0;
  const char *frames[2] = {"sonar_left_link", "sonar_right_link"};
  for (int i = 0; i < 2; i++) {
    sensor_msgs__msg__Range__init(&rangeMsg[i]);
    rosidl_runtime_c__String__assign(&rangeMsg[i].header.frame_id, frames[i]);
    rangeMsg[i].radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
    rangeMsg[i].field_of_view = SONAR_FOV;
    rangeMsg[i].min_range = 0.02f;
    rangeMsg[i].max_range = SONAR_MAX_RANGE;
  }
}

// ------------------------------------------------------------------ sonar (non-blocking)
static void triggerSonar(uint8_t i) {
  echoDone[i] = false;
  inEcho[i] = false;
  digitalWrite(TRIG[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
}

static void sonarStep() {
  if (millis() - lastSonar < SONAR_PERIOD_MS) return;
  lastSonar = millis();
  // finish the measurement started last period
  uint8_t i = sonarCur;
  float r = INFINITY;
  if (echoDone[i] && echoDur[i] > 0 && echoDur[i] < SONAR_TIMEOUT_US) {
    r = echoDur[i] / 5800.0f;          // 58 us per cm round trip -> metres
  }
  if (state == AGENT_CONNECTED) {
    int64_t ms = rmw_uros_epoch_millis();
    rangeMsg[i].header.stamp.sec = (int32_t)(ms / 1000);
    rangeMsg[i].header.stamp.nanosec = (uint32_t)((ms % 1000) * 1000000);
    rangeMsg[i].range = r;
    RCSOFT(rcl_publish(&pubRange[i], &rangeMsg[i], NULL))
  }
  sonarCur = 1 - sonarCur;             // alternate to avoid cross-talk
  triggerSonar(sonarCur);
}

static void outputsStep() {
  uint32_t now = millis();
  if (now - lastMotorCmd > MOTOR_TIMEOUT_MS) stopMotors();
  bool phase = (now / BLINK_HALF_MS) % 2 == 0;
  ledWrite(PIN_LED_L, phase && (blinkMode == 1 || blinkMode == 3));
  ledWrite(PIN_LED_R, phase && (blinkMode == 2 || blinkMode == 3));
  static bool toneOn = false;
  bool want = buzzerOn && ((now / 200) % 2 == 0);       // beep-beep
  if (want != toneOn) {
#if BUZZER_PASSIVE
    toneWrite(PIN_BUZZER, CH_BUZ, want ? 2000 : 0);
#else
    digitalWrite(PIN_BUZZER, want);
#endif
    toneOn = want;
  }
  digitalWrite(PIN_STATUS_LED, state == AGENT_CONNECTED);
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  // motors off first (GPIO 14 toggles during boot, so the L298N may twitch until here)
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pwmInit(PIN_ENA, CH_A, PWM_FREQ);
  pwmInit(PIN_ENB, CH_B, PWM_FREQ);
  stopMotors();
#if BUZZER_PASSIVE
  pwmInit(PIN_BUZZER, CH_BUZ, 2000);
  toneWrite(PIN_BUZZER, CH_BUZ, 0);
#else
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
#endif
  // ECHO pins 35/39 are input-only with no internal pull resistors: the HC-SR04 drives them.
  for (int i = 0; i < 2; i++) { pinMode(TRIG[i], OUTPUT); digitalWrite(TRIG[i], LOW); pinMode(ECHO[i], INPUT); }
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_L), echoIsrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO_R), echoIsrR, CHANGE);
  if (PIN_LED_L >= 0) pinMode(PIN_LED_L, OUTPUT);
  if (PIN_LED_R >= 0) pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_STATUS_LED, OUTPUT);

#if defined(USE_WIFI)
  IPAddress agent(AGENT_IP);
  set_microros_wifi_transports((char *)WIFI_SSID, (char *)WIFI_PASS, agent, AGENT_PORT);
  WiFi.setSleep(false);   // modem power-save delays every packet by 100+ ms: sonar and motor lag
#else
  Serial.begin(115200);
  set_microros_serial_transports(Serial);
#endif
  initMessages();
  triggerSonar(sonarCur);
}

void loop() {
  switch (state) {
    case WAITING_AGENT:
      EVERY_MS(500, state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) ? AGENT_AVAILABLE : WAITING_AGENT);
      break;
    case AGENT_AVAILABLE:
      if (createEntities()) state = AGENT_CONNECTED;
      else { destroyEntities(); state = WAITING_AGENT; }
      break;
    case AGENT_CONNECTED:
      EVERY_MS(500, state = (rmw_uros_ping_agent(100, 3) == RMW_RET_OK) ? AGENT_CONNECTED : AGENT_DISCONNECTED);
      if (state == AGENT_CONNECTED) rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      break;
    case AGENT_DISCONNECTED:
      stopMotors();
      blinkMode = 0;
      buzzerOn = false;
      destroyEntities();
      state = WAITING_AGENT;
      break;
  }
  sonarStep();
  outputsStep();
}
