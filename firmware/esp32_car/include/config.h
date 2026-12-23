#pragma once
// ===================== pins =====================
// Matches the car as it is actually wired (NodeMCU ESP-32S 38-pin, see the wiring
// diagram in the README). Same pins as the team's non-ROS Arduino firmware.
// L298N motor driver (ENA/ENB jumpers removed). L298N inputs accept 3.3 V logic.
#define PIN_ENA 25   // PWM  left motors  (OUT1/OUT2, front+rear in parallel)
#define PIN_IN1 26
#define PIN_IN2 27
#define PIN_ENB 32   // PWM  right motors (OUT3/OUT4, front+rear in parallel)
#define PIN_IN3 14
#define PIN_IN4 33
// HC-SR04 at the rear. ECHO goes to the input-only pins 35 / 39 ("SN" on the board).
// The sensor is powered from 5 V, so ECHO is 5 V: put a divider on each ECHO wire
// (ECHO -> 1k -> GPIO, GPIO -> 2k -> GND). The ESP32 is a 3.3 V part.
// Left/right are seen from the driver's seat (facing forward). On the car the sensor
// wired to 19/35 sits on the RIGHT (the wiring diagram calls it "rear-left": it is
// labelled as seen from behind the car), so 19/35 is right and 23/39 is left.
#define PIN_TRIG_L 23
#define PIN_ECHO_L 39
#define PIN_TRIG_R 19
#define PIN_ECHO_R 35
// buzzer + status LED
#define PIN_BUZZER 4
#define BUZZER_PASSIVE 0    // 0 = active buzzer (beeps by itself on 3.3 V), 1 = passive (needs a tone)
#define PIN_STATUS_LED 2    // on-board blue LED: on = connected to the micro-ROS agent
// Blinker LEDs are optional (the car has none yet). Free pins: LED + 220 ohm -> GND.
// Set to -1 to disable.
#define PIN_LED_L 16
#define PIN_LED_R 17

// ===================== behaviour =====================
#define MOTOR_TIMEOUT_MS 500     // stop if no /motors/pwm for this long
#define SONAR_PERIOD_MS 35       // one sensor every 35 ms (alternating, no cross-talk)
#define SONAR_TIMEOUT_US 25000   // ~4.3 m, longer = "no echo" (+inf)
#define SONAR_MAX_RANGE 4.0f
#define SONAR_FOV 0.26f          // rad (~15 deg)
#define BLINK_HALF_MS 330
#define PWM_FREQ 1000        // the L298N is slow: at 20 kHz most of the power is lost and the motors only hum
#define PWM_BITS 8

// ===================== WiFi transport (env:wifi only) =====================
// Default: the laptop makes a WiFi hotspot (see README) and is then always 10.42.0.1.
// Using a router/phone hotspot instead? Put that network here and the laptop's IP
// on it (ip -br addr) in AGENT_IP. The ESP32 only does 2.4 GHz WiFi.
#define WIFI_SSID "DrowsyCar-ROS"
#define WIFI_PASS "drowsycar123"
#define AGENT_IP 10, 42, 0, 1       // laptop running the micro-ROS agent
#define AGENT_PORT 8888
