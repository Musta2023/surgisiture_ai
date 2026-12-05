#!/usr/bin/env bash
# SURGISUTURE AI — Helper CLI for ROS 2 Jazzy workspace & bench communication tests.
# Safety note: this script NEVER arms servos automatically.

set -euo pipefail

WS_DIR="${HOME}/surgisuture_ws"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
WS_SETUP="${WS_DIR}/install/setup.bash"

source_ros() {
  # Temporarily disable unbound-variable check while sourcing ROS setup scripts
  set +u
  # shellcheck disable=SC1090
  source "${ROS_SETUP}"
  if [ -f "${WS_SETUP}" ]; then
    # shellcheck disable=SC1090
    source "${WS_SETUP}"
  fi
  set -u
}

usage() {
  cat << 'EOF'
SURGISUTURE AI — ROS 2 Helper CLI

Usage: surgisuture <command> [args]

Workspace commands:
  build                         Build workspace (colcon --symlink-install --parallel-workers 2)
  test                          Run unit/lint tests and print summary
  foundation                    Launch Milestone 1 diagnostics foundation
  ports                         List connected /dev/ttyUSB* and /dev/serial/by-path/*

Master-Slave communication test commands (ESP32 A GPIO 25 -> Jetson -> ESP32 B GPIO 12):
  comm-test [MASTER] [SLAVE]    Launch Master+Teleop+Slave (default: /dev/ttyUSB0 /dev/ttyUSB1)
  status                        Print one HardwareStatus snapshot for Master and Slave
  adc                           Stream live Master potentiometer ADC values (0..4095)
  arm                           Explicitly ARM ESP32 B Slave servo (operator confirmation)
  disarm                        DISARM ESP32 B Slave servo
  estop [REASON]                Engage software E-stop latch
  estop-reset                   Release software E-stop latch (remains DISARMED)
EOF
}

cmd="${1:-help}"
shift || true

case "${cmd}" in
  help|-h|--help)
    usage
    ;;
  ports)
    shopt -s nullglob
    matches=(/dev/ttyUSB* /dev/ttyACM* /dev/serial/by-path/*)
    if [ ${#matches[@]} -eq 0 ]; then
      echo "No USB serial devices found."
    else
      ls -la "${matches[@]}"
    fi
    ;;
  build)
    source_ros
    cd "${WS_DIR}"
    colcon build --symlink-install --parallel-workers 2 "$@"
    ;;
  test)
    source_ros
    cd "${WS_DIR}"
    colcon test --parallel-workers 2 "$@"
    colcon test-result --verbose
    ;;
  foundation)
    source_ros
    exec ros2 launch surgisuture_bringup foundation.launch.py "$@"
    ;;
  comm-test)
    source_ros
    master_port="${1:-/dev/ttyUSB0}"
    slave_port="${2:-/dev/ttyUSB1}"
    exec ros2 launch surgisuture_bringup master_slave_test.launch.py \
      "master_port:=${master_port}" \
      "slave_port:=${slave_port}"
    ;;
  status)
    source_ros
    echo "=== ESP32 A Master (/surgisuture/hardware/esp32_master/status) ==="
    timeout 4 ros2 topic echo /surgisuture/hardware/esp32_master/status --once || echo "(no Master status received)"
    echo "=== ESP32 B Slave (/surgisuture/hardware/esp32_slave/status) ==="
    timeout 4 ros2 topic echo /surgisuture/hardware/esp32_slave/status --once || echo "(no Slave status received)"
    ;;
  adc)
    source_ros
    exec ros2 topic echo /surgisuture/hardware/esp32_master/raw_adc
    ;;
  arm)
    source_ros
    exec ros2 service call /surgisuture/comm_test/set_arm_state \
      surgisuture_interfaces/srv/SetArmState "{arm: true, operator_confirmed: true}"
    ;;
  disarm)
    source_ros
    exec ros2 service call /surgisuture/comm_test/set_arm_state \
      surgisuture_interfaces/srv/SetArmState "{arm: false, operator_confirmed: true}"
    ;;
  estop)
    source_ros
    reason="${1:-operator_cli_estop}"
    exec ros2 service call /surgisuture/comm_test/trigger_estop \
      surgisuture_interfaces/srv/TriggerEStop "{engage: true, reason: '${reason}'}"
    ;;
  estop-reset)
    source_ros
    exec ros2 service call /surgisuture/comm_test/trigger_estop \
      surgisuture_interfaces/srv/TriggerEStop "{engage: false, reason: 'operator_reset'}"
    ;;
  *)
    echo "Unknown command: ${cmd}" >&2
    usage
    exit 1
    ;;
esac
