#!/usr/bin/env python3
"""Interactive 1-by-1 Joint Sign & Mapping Calibration Helper for SURGISUTURE AI.

Runs alongside `teleop_gazebo.launch.py` and steps through joint_1..joint_6 one at a time:
  - Isolates each joint via `single_joint_test_index`,
  - Shows live ESP32 raw angle (deg), mapped Slave target (rad), actual Gazebo angle (rad),
    and URDF limit-clamp alerts,
  - Lets you press 'f' to flip that joint's sign (+1/-1) live in Gazebo and 'n' for next joint,
  - Prints the final verified `dir_j1..dir_j6` block ready to paste into master_params.yaml.
"""

import json
import sys
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


JOINT_DESCRIPTIONS = [
    ('joint_1', 'axis=(0,0,1) Base Yaw       : +rad = CCW looking from above'),
    ('joint_2', 'axis=(0,1,0) Shoulder Pitch : +rad = tilts arm FORWARD (+X)'),
    ('joint_3', 'axis=(0,1,0) Elbow Pitch    : +rad = bends forearm FORWARD/DOWN from vertical'),
    ('joint_4', 'axis=(1,0,0) Forearm Roll   : +rad = rolls CW looking from elbow toward wrist'),
    ('joint_5', 'axis=(0,1,0) Wrist Pitch    : +rad = pitches wrist DOWNWARD'),
    ('joint_6', 'axis=(1,0,0) Wrist Roll     : +rad = rolls gripper CW looking along fingers'),
]


class AxisCalibrator(Node):
    def __init__(self) -> None:
        super().__init__('teleop_axis_calibrator')
        self.diag = {}
        self.slave_q = {}
        self.create_subscription(String, '/master_teleop/diagnostics', self._on_diag, 10)
        self.create_subscription(JointState, '/joint_states', self._on_slave, 20)
        self.cli = self.create_client(SetParameters, '/master_teleop_node/set_parameters')

    def _on_diag(self, msg: String) -> None:
        try:
            self.diag = json.loads(msg.data)
        except Exception:
            pass

    def _on_slave(self, msg: JointState) -> None:
        self.slave_q = dict(zip(msg.name, msg.position))

    def set_param(self, name: str, val) -> bool:
        if not self.cli.wait_for_service(timeout_sec=2.0):
            print('ERROR: /master_teleop_node/set_parameters service not found!')
            return False
        p = Parameter()
        p.name = name
        pv = ParameterValue()
        if isinstance(val, int):
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = val
        else:
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = float(val)
        p.value = pv
        req = SetParameters.Request(parameters=[p])
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
        return bool(fut.done() and fut.result() and fut.result().results[0].successful)


def main() -> None:
    rclpy.init()
    node = AxisCalibrator()
    dirs = [1.0] * 6
    try:
        print('\n=== SURGISUTURE AI — 1-by-1 Joint Sign Calibration ===')
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.diag:
                dirs = list(node.diag.get('directions', dirs))
                break

        for idx, (jname, desc) in enumerate(JOINT_DESCRIPTIONS):
            node.set_param('single_joint_test_index', idx)
            print(f'\n--- [{idx + 1}/6] Isolating {jname} ({desc}) ---')
            while True:
                for _ in range(12):
                    rclpy.spin_once(node, timeout_sec=0.05)
                raw_deg = node.diag.get('raw_master_deg', [0.0] * 6)
                clamped = node.diag.get('clamped_joints', [False] * 6)
                s_rad = node.slave_q.get(jname, 0.0)
                print(
                    f'  dir_j{idx+1}={dirs[idx]:+.1f} | ESP32 raw={raw_deg[idx]:+7.2f} deg | '
                    f'Gazebo {jname}={s_rad:+.3f} rad ({s_rad*57.2958:+.1f} deg) | clamped={clamped[idx]}'
                )
                ans = input("  Move physical joint -> [f]lip sign, [r]efresh reading, [n]ext joint, [q]uit: ").strip().lower()
                if ans == 'f':
                    dirs[idx] = -dirs[idx]
                    node.set_param(f'dir_j{idx + 1}', dirs[idx])
                    time.sleep(0.3)
                elif ans == 'n':
                    break
                elif ans == 'q':
                    return

        node.set_param('single_joint_test_index', -1)
        print('\n=== VERIFIED DIRECTIONS (paste into master_params.yaml) ===')
        for i in range(6):
            print(f'    dir_j{i + 1}: {dirs[i]:.1f}')
        print('All 6 joints unlocked (single_joint_test_index = -1).')
    finally:
        try:
            node.set_param('single_joint_test_index', -1)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main() or 0)
