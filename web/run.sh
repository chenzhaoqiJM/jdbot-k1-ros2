#!/usr/bin/env bash
set -eo pipefail
cd "${JDBOT_WS:-$HOME/jdbot_ws}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export JDBOT_MAPS="${JDBOT_MAPS:-$PWD/maps}"
# CP2102 may re-enumerate as ttyUSB1 after a USB reconnect. Keep the installed
# driver configuration intact and override only the serial port for this web service.
port="${JDBOT_LIDAR_PORT:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
if [[ -z "${JDBOT_LIDAR_PARAMS:-}" && ( -e "$port" || -n "${JDBOT_LIDAR_PORT:-}" ) ]]; then
  [[ "$port" =~ ^/dev/[a-zA-Z0-9_./-]+$ ]] || { echo "Invalid lidar port"; exit 1; }
  config="$PWD/install/jdbot_base_bringup/share/jdbot_base_bringup/config/ydlidar_jdbot.yaml"
  cache="${XDG_CACHE_HOME:-$HOME/.cache}/jdbot_web"
  mkdir -p "$cache"
  tmp=$(mktemp "$cache/params.XXXXXX")
  sed -E "s|^([[:space:]]*port:).*|\1 $port|" "$config" > "$tmp"
  export JDBOT_LIDAR_PARAMS="$cache/ydlidar.yaml"
  mv "$tmp" "$JDBOT_LIDAR_PARAMS"
fi
# When starting over SSH, restrict HTTP access to that workstation by default.
if [[ -n "${SSH_CONNECTION:-}" ]]; then
  read -r client _ host _ <<< "$SSH_CONNECTION"
  export JDBOT_BIND="${JDBOT_BIND:-$host}"
  export JDBOT_CLIENT="${JDBOT_CLIENT:-$client}"
fi
exec install/jdbot_web/lib/jdbot_web/jdbot_web
