#pragma once
// ===================== pins (ESP32 DevKit v1, 30/38 pin) =====================
// L298N motor driver (remove the ENA/ENB jumpers). L298N inputs accept 3.3 V logic.
#define PIN_ENA 25   // PWM left motor
#define PIN_IN1 26
#define PIN_IN2 27
#define PIN_ENB 32   // PWM right motor
#define PIN_IN3 14
#define PIN_IN4 13
// HC-SR04: powered from 5 V, so ECHO is 5 V -> use a divider (1k + 2k) into the ESP32!
#define PIN_TRIG_L 18
#define PIN_ECHO_L 19
#define PIN_TRIG_R 22
#define PIN_ECHO_R 23
// blinkers, buzzer, status LED
#define PIN_LED_L 16
#define PIN_LED_R 17
#define PIN_BUZZER 4
#define PIN_STATUS_LED 2    // on-board blue LED: on = connected to the micro-ROS agent

// ===================== behaviour =====================
#define MOTOR_TIMEOUT_MS 500     // stop if no /motors/pwm for this long
#define SONAR_PERIOD_MS 35       // one sensor every 35 ms (alternating, no cross-talk)
#define SONAR_TIMEOUT_US 25000   // ~4.3 m, longer = "no echo" (+inf)
#define SONAR_MAX_RANGE 4.0f
#define SONAR_FOV 0.26f          // rad (~15 deg)
#define BLINK_HALF_MS 330
#define PWM_FREQ 20000
#define PWM_BITS 8

// ===================== WiFi transport (env:wifi only) =====================
#define WIFI_SSID "your-ssid"
#define WIFI_PASS "your-password"
#define AGENT_IP 192, 168, 1, 100   // laptop running the micro-ROS agent
#define AGENT_PORT 8888
