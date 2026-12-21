#!/usr/bin/env bash
# Turns the laptop's WiFi into a 2.4 GHz hotspot for the ESP32 (WiFi build of the firmware).
# The laptop is then always 10.42.0.1, which is AGENT_IP in firmware/esp32_car/include/config.h.
# The SSID/password here must match WIFI_SSID/WIFI_PASS there.
#
#   ./scripts/wifi_hotspot.sh          start the hotspot
#   ./scripts/wifi_hotspot.sh off      stop it (the laptop reconnects to its normal WiFi)
#
# While it runs, the laptop's WiFi card is busy with the hotspot: use ethernet for internet.
set -euo pipefail
SSID="${SSID:-DrowsyCar-ROS}"
PASS="${PASS:-drowsycar123}"
IFACE="${IFACE:-$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')}"

if [ "${1:-}" = "off" ]; then
  nmcli con down Hotspot && echo "Hotspot stopped."
  exit 0
fi
nmcli dev wifi hotspot ifname "$IFACE" con-name Hotspot ssid "$SSID" password "$PASS" band bg
echo "Hotspot '$SSID' is up on $IFACE. Laptop IP for the ESP32:"
ip -4 -br addr show "$IFACE"
echo "Now run: ros2 launch drowsy_car hardware.launch.py transport:=udp"
