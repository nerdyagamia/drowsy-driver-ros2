# drowsy_car — drowsy-driver pull-over system (ROS 2 Jazzy · Gazebo · ESP32 micro-ROS)

The laptop camera watches the driver. When they doze off, the car:

1. **warns** the driver: alarm on the laptop speakers, spoken warning, and the buzzer on the car
2. **turns on the blinker** toward a free lane, picked using the **left and right HC-SR04** sensors
   (a lane counts as free when the side reading is greater than `free_threshold`)
3. **changes lane** (an S-shaped manoeuvre that shifts the car exactly one lane sideways)
4. **slows down gently to a stop** with the hazard lights on, and stays stopped until you reset it

If neither side is free, it puts the hazards on, slows down and waits for a gap. If no gap opens within
`gap_timeout`, it stops in its own lane.

The same detector and the same decision logic run in all three modes:

| Mode | Command | Uses |
|---|---|---|
| 1. Standalone demo | `ros2 run drowsy_car standalone_sim` | camera + 2D top-down road, no ROS graph or Gazebo |
| 2. ROS 2 + Gazebo | `ros2 launch drowsy_car sim.launch.py` | camera + Gazebo model of the kit car, traffic, simulated sonars |
| 3. Real car | `ros2 launch drowsy_car hardware.launch.py` | camera + **ESP32 (micro-ROS)** + L298N + 2× HC-SR04 |

## Install

Ubuntu 24.04 + ROS 2 Jazzy (`ros-jazzy-desktop`, `ros-jazzy-ros-gz`, `ros-jazzy-xacro`).

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/nerdyagamia/drowsy-driver-ros2.git drowsy_car
./drowsy_car/scripts/setup_microros_agent.sh        # builds the micro-ROS agent (only needed for the real car)
cd ~/ros2_ws && colcon build --symlink-install --packages-select drowsy_car
source install/setup.bash
```
The 54 MB facial-landmark model is downloaded automatically into `~/.cache/drowsy_car` on the first run.
**MediaPipe is not used on purpose:** installing it upgrades numpy to 2.x and breaks `cv_bridge` and the other
ROS 2 Jazzy Python packages. Only the system OpenCV 4.6 is used.

## How detection works (`drowsy_car/detector.py`)

* Face: OpenCV DNN ResNet-10 SSD (`models/res10.caffemodel`)
* 68 landmarks: OpenCV FacemarkLBF
* **EAR** (eye aspect ratio) for both eyes, calibrated to you during the first 3 s. Keep your eyes open
  and look at the camera; press `c` to recalibrate.
* **Eye-state classifier** (HOG features + RBF SVM, `models/eye_state_svm.xml`) trained on the Kaggle
  [Drowsiness Dataset](https://www.kaggle.com/datasets/dheerajperumandla/drowsiness-dataset)
  (`train/Open`, `train/Closed`), 95.9 % validation accuracy. Its score is averaged with the EAR vote.
  To retrain:
  ```bash
  mkdir -p ~/ros2_ws/datasets/drowsiness-dataset && cd ~/ros2_ws/datasets
  curl -L -o d.zip https://www.kaggle.com/api/v1/datasets/download/dheerajperumandla/drowsiness-dataset
  unzip -q d.zip -d drowsiness-dataset
  ros2 run drowsy_car train_eye_classifier --data ~/ros2_ws/datasets/drowsiness-dataset \
      --out ~/ros2_ws/src/drowsy_car/models/eye_state_svm.xml
  ```
* The driver counts as **DROWSY** when any of these happens:
  * eyes closed continuously for `closed_time` (1.5 s)
  * PERCLOS (share of closed-eye frames over 20 s) of at least 45 %
  * no face visible for 3 s (head dropped)
  * once you are awake again (face visible, eyes open for `awake_time` = 2 s) drowsy clears and the alarm
    stops; a pull-over that already started still finishes and stops the car. Dozing off again re-triggers.

  Yawns are counted and shown, but they don't trigger a pull-over.

Camera-window keys: `s` start, `r` reset, `space` emergency stop, `c` recalibrate, `d` fake drowsiness
(for testing), `q` quit. Standalone only: `1`/`2` toggle a car in the left/right lane.

## 1. Standalone demo
```bash
ros2 run drowsy_car standalone_sim            # --no-sound to mute
```
The car starts when calibration finishes. Close your eyes for 1.5 s and watch it pull over.

## 2. Gazebo simulation
```bash
ros2 launch drowsy_car sim.launch.py                    # car in the LEFT lane -> pulls over right
ros2 launch drowsy_car sim.launch.py traffic:=right     # pulls over left
ros2 launch drowsy_car sim.launch.py traffic:=both      # waits for a gap (traffic overtakes), then merges
ros2 launch drowsy_car sim.launch.py traffic:=none rviz:=true
# other args: gui:=false (headless)  sound:=false  detector:=false  camera_index:=1
```
The car starts cruising 6 s after launch. Without the camera you can trigger it by hand:
`ros2 topic pub -1 --qos-durability transient_local /driver/drowsy std_msgs/msg/Bool "{data: true}"`

The road is scaled to the kit: lanes are 0.5 m wide, the car is 0.16 m wide. The HC-SR04s work like **side
mirrors**: they sit on the rear corners, angled 45° backward-outward, and watch for a car coming up in the next
lane. They measure along the diagonal (sideways ≈ 0.7 × reading). A car in the next lane 0.3–0.85 m behind reads
about 0.46–0.80 m and a free lane about 1.1 m (to the barrier), so `free_threshold` is 0.90 m. Like real
mirrors they have a blind spot right beside the car. When a car overtakes and leaves the beam, that side stays
blocked for `blind_spot_hold` (4 s) while the car keeps slowing, so it only moves over once the other car is
fully ahead. The traffic cars start 0.55 m behind the ego car.

## 3. Real car — ESP32 + micro-ROS

```
laptop                                                         ESP32 (micro-ROS node /esp32_car)
 detector ─/driver/drowsy─► controller ─/cmd_vel─► motor_mixer ─/motors/pwm──►  L298N ─► TT motors
                               │  ▲      ─/car/blinker──────────────────────►  blinker LEDs
                               │  │      ─/car/alarm────────────────────────►  buzzer
 alarm (laptop speakers) ◄─────┘  └──────/ultrasonic/left|right (Range)◄────  2× HC-SR04
                       micro_ros_agent  ⇆  USB serial (or WiFi UDP)
```
The ESP32 only drives outputs and reads the sensors. Speed, trim and direction calibration lives in the
`motor_mixer` node (ROS parameters), so tuning never needs a reflash.

### Wiring (NodeMCU ESP-32S, 38 pin) — pins are set in `firmware/esp32_car/include/config.h`

This is how the car is actually wired (the same pins as the team's first, non-ROS Arduino firmware).

| Part | Pin | → ESP32 |
|---|---|---|
| L298N | ENA (jumper removed) | GPIO 25 (PWM) |
| | IN1 / IN2 | GPIO 26 / 27 — left motors (front + rear in parallel) on OUT1/OUT2 |
| | ENB (jumper removed) | GPIO 32 (PWM) |
| | IN3 / IN4 | GPIO 14 / 33 — right motors (front + rear in parallel) on OUT3/OUT4 |
| | +12V / GND | 3S 18650 pack (11.1–12.6 V) via the switch / battery − **and ESP32 GND (common ground!)** |
| | +5V out (5V-EN jumper ON) | breadboard + rail → ESP32 **5V/VIN** pin, sonar VCC |
| HC-SR04 rear-left (rear-left corner, aimed 45° backward-left like a mirror) | TRIG / ECHO | GPIO 19 / GPIO 35 **via divider** |
| HC-SR04 rear-right (rear-right corner, aimed 45° backward-right) | TRIG / ECHO | GPIO 23 / GPIO 39 ("SN") **via divider** |
| HC-SR04 VCC / GND | | + rail (5 V) / − rail |
| Buzzer + / − | | GPIO 4 / GND (active buzzer; set `BUZZER_PASSIVE 1` for a passive one) |
| Blinker LEDs (optional, not fitted yet) + 220 Ω | | GPIO 16 / GPIO 17 (set to -1 in `config.h` to disable) |
| On-board LED | | GPIO 2: lit = connected to the agent |

⚠️ **The HC-SR04's ECHO pin outputs 5 V and the ESP32 is a 3.3 V part.** The first wiring sent ECHO straight
to GPIO 35/39. Add a divider on each ECHO: ECHO → 1 kΩ → GPIO, and GPIO → 2 kΩ → GND. TRIG can be driven
straight from the ESP32.

⚠️ **Power.** The L298N's 5 V regulator (about 0.5 A) feeds the ESP32, its WiFi and both sonars. When the
motors start, the battery voltage dips and the ESP32 can brown out and reboot. Symptoms: the car jerks or stops
for no reason, WiFi drops, the blue LED goes off. Fixes, from cheapest: a 470–1000 µF capacitor across the
+ and − rails next to the ESP32; fully charged cells; best is a small buck converter (LM2596 / MP1584, set to
5 V) from the battery straight to the ESP32 5V pin. A full 3S pack is 12.6 V, which is right at the limit
for keeping the 5V-EN jumper on.

**For the lane change, the sonars must look sideways-back, not straight back.** Mount them on the rear corners
angled about 45° outward, like side mirrors. Pointing straight back, they only see the floor or a car directly
behind you, never one in the next lane.

### Flash the firmware (PlatformIO)
```bash
python3 -m venv ~/.platformio/penv && ~/.platformio/penv/bin/pip install platformio   # once
cd ~/ros2_ws/src/drowsy_car/firmware/esp32_car
~/.platformio/penv/bin/pio run -e serial -t upload    # USB serial transport
~/.platformio/penv/bin/pio run -e wifi -t upload      # WiFi transport (edit include/config.h first)
```
Build in a terminal **without ROS sourced**: micro_ros_platformio compiles its own micro-ROS library, and a
sourced ROS environment breaks that build. The first build takes several minutes. If the upload hangs at
`Connecting....`, hold the board's **BOOT** button until it starts writing. Turn the battery off while
flashing over USB, or lift the car's wheels off the floor.

### WiFi (the car and the laptop talk over WiFi, no cable)
The ESP32 joins a WiFi network and sends UDP to the micro-ROS agent on the laptop (port 8888).
The easiest setup is to let **the laptop make the hotspot**: then the laptop is always `10.42.0.1`, which is
already the default in `config.h`.
1. Flash the WiFi build once over USB: `pio run -e wifi -t upload` (SSID `DrowsyCar-ROS`,
   password `drowsycar123`, agent `10.42.0.1`; change them in `include/config.h` and `scripts/wifi_hotspot.sh`
   together).
2. On the laptop: `./scripts/wifi_hotspot.sh` (the laptop's WiFi becomes the hotspot; use ethernet for internet).
3. If the firewall is on, allow the agent once: `sudo ufw allow 8888/udp`.
4. `ros2 launch drowsy_car hardware.launch.py transport:=udp`, then switch the car on. Unplug the USB.
Using a router or phone hotspot instead: put its SSID/password in `config.h` and the laptop's IP on that network
(`ip -br addr`) in `AGENT_IP`, then reflash. Laptop and car must be on the same 2.4 GHz network.

### Run
```bash
ros2 launch drowsy_car hardware.launch.py                      # ESP32 on /dev/ttyUSB0
ros2 launch drowsy_car hardware.launch.py port:=/dev/ttyACM0   # some boards show up as ACM
ros2 launch drowsy_car hardware.launch.py transport:=udp       # WiFi build
```
Check the link: the blue LED should light, and `ros2 node list` should show `/esp32_car`.
Then try `ros2 topic echo /ultrasonic/left`.
If the agent connects but nothing happens, press the ESP32's **EN** (reset) button once.
Press `s` in the camera window to start and `space` for the emergency stop. The motors stop within 0.5 s if
commands stop arriving or the agent is lost.

**Ubuntu gotcha:** CP210x/CH340 boards appear as `/dev/ttyUSB0`, but the `brltty` package can grab them,
so the port disappears. If that happens, run `sudo apt remove brltty`. Your user must be in the `dialout` group.

### Calibrate (TT motors have no encoders, so the lane change is timed)
These are live parameters on `motor_mixer` (`ros2 param set /motor_mixer left_trim 0.92`); save the final
values in `config/hardware.yaml`.
1. **Direction:** if a wheel turns backwards, set `invert_left` / `invert_right`.
2. **Straight line:** if the car drifts, lower `left_trim` or `right_trim` on the faster side.
3. **Speed:** `ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"` for 5 s
   (with only the agent and `motor_mixer` running). If it travels 1.2 m instead of 1.0 m, multiply
   `max_wheel_speed` by 1.2.
4. **Lanes:** set `lane_width` (the sideways distance you want) and `free_threshold` (the distance below
   which a side counts as occupied) in `config/hardware.yaml`.

## Topics
| Topic | Type | From → to |
|---|---|---|
| `/driver/drowsy` | std_msgs/Bool (latched) | detector → controller |
| `/cmd_vel` | geometry_msgs/Twist | controller → Gazebo DiffDrive / motor_mixer |
| `/motors/pwm` | std_msgs/Int16MultiArray `[left, right]` | motor_mixer → ESP32 |
| `/ultrasonic/left`, `/ultrasonic/right` | sensor_msgs/Range (+inf = no echo) | ESP32 / sim_sonar → controller |
| `/car/blinker` | std_msgs/String `off\|left\|right\|hazard` | controller → ESP32 / sim_blinker / HUD |
| `/car/alarm` | std_msgs/Bool | controller → ESP32 buzzer / laptop alarm |
| `/car/state` | std_msgs/String | controller → HUD |
| `/car/command` | std_msgs/String `start\|reset\|stop` | camera window keys → controller, detector |

## Tests
```bash
cd ~/ros2_ws/src/drowsy_car && python3 -m pytest test
```
These are closed-loop tests of the pull-over logic for left-, right-, both- and none-blocked traffic, plus
sensor timeouts and the motor mixing.

## Files
```
drowsy_car/detector.py        face, landmarks, EAR/MAR, SVM fusion, drowsiness decision, HUD
drowsy_car/lane_change.py     pull-over state machine (shared)
drowsy_car/*_node.py          ROS 2 wrappers (detector, controller, alarm)
drowsy_car/motor_mixer.py     /cmd_vel -> /motors/pwm for the ESP32
drowsy_car/sim_nodes.py       Gazebo helpers (sonar->Range, traffic, blinker LEDs)
drowsy_car/standalone_sim.py  no-ROS demo
firmware/esp32_car/           PlatformIO micro-ROS firmware
urdf/kit_car.urdf.xacro       kit-car look-alike (Gazebo + RViz)
worlds/gen_highway.py         generates worlds/highway.sdf
scripts/setup_microros_agent.sh
scripts/wifi_hotspot.sh       laptop WiFi hotspot for the ESP32 (WiFi build)
```
