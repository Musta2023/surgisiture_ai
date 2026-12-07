"""ROS 2 20-State Supervised Suturing Mission FSM Node."""

import json
import os
import yaml

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from surgisuture_mission.fsm_engine import MissionState, load_fsm_from_yaml


class MissionFSMNode(Node):
    def __init__(self) -> None:
        super().__init__('surgisuture_mission_fsm')
        share = get_package_share_directory('surgisuture_mission')
        default_cfg = os.path.join(share, 'config', 'mission_fsm.yaml')

        self.declare_parameter('fsm_config', default_cfg)
        self.declare_parameter('auto_advance', False)
        self.declare_parameter('tick_hz', 5.0)
        self.declare_parameter('mission_id', 'mission_001')

        with open(str(self.get_parameter('fsm_config').value), 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f)

        self.fsm = load_fsm_from_yaml(cfg)
        self._auto_advance = bool(self.get_parameter('auto_advance').value)
        self._mission_id = str(self.get_parameter('mission_id').value)
        self._episode_counter = 0

        self._state_pub = self.create_publisher(String, '/suturing/fsm/state', 10)
        self._episode_pub = self.create_publisher(String, '/suturing/fsm/episode_event', 10)
        self._attach_cli = self.create_client(SetBool, '/suturing/needle/attach')

        self.create_subscription(String, '/suturing/contact_state', self._on_contact, 10)
        self.create_subscription(Bool, '/suturing/collision_alarm', self._on_collision_alarm, 10)

        self.create_service(Trigger, '/suturing/fsm/step_trigger', self._srv_step)
        self.create_service(Trigger, '/suturing/fsm/operator_approve', self._srv_approve)
        self.create_service(Trigger, '/suturing/fsm/operator_abort', self._srv_abort)
        self.create_service(Trigger, '/suturing/fsm/recover', self._srv_recover)

        self._last_contact_ok = False
        rate = max(1.0, float(self.get_parameter('tick_hz').value))
        self._timer = self.create_timer(1.0 / rate, self._on_tick)
        self._publish_state()
        self.get_logger().info(
            f'MissionFSMNode started ({self._mission_id}, 20 states, auto_advance={self._auto_advance})'
        )

    def _on_contact(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            if d.get('in_contact'):
                self._last_contact_ok = True
        except Exception:
            pass

    def _on_collision_alarm(self, msg: Bool) -> None:
        if msg.data and self.fsm.state != MissionState.ERROR_RECOVERY:
            self.fsm.trigger_collision('External /suturing/collision_alarm triggered')
            self._emit_episode_event('FAILED_COLLISION')
            self._publish_state()

    def _emit_episode_event(self, status: str) -> None:
        spec = self.fsm.specs[self.fsm.state]
        self._episode_counter += 1
        evt = {
            'mission_id': self._mission_id,
            'episode_id': f'EP_{self._episode_counter:03d}_{spec.episode_tag}',
            'state_id': int(self.fsm.state),
            'state_name': self.fsm.state.name,
            'pair_index': self.fsm.active_pair_index,
            'status': status,
            'operator_intervention': self.fsm.state == MissionState.ERROR_RECOVERY,
        }
        self._episode_pub.publish(String(data=json.dumps(evt)))

    def _publish_state(self) -> None:
        spec = self.fsm.specs[self.fsm.state]
        payload = {
            'mission_id': self._mission_id,
            'state_id': int(self.fsm.state),
            'state_code': f'{int(self.fsm.state):02d}',
            'state_name': self.fsm.state.name,
            'objective': spec.objective,
            'episode_tag': spec.episode_tag,
            'pair_index': self.fsm.active_pair_index,
            'target_pair_count': self.fsm.target_pair_count,
            'motion_halted': self.fsm.motion_halted,
            'operator_approved': self.fsm.operator_approved,
            'last_error': self.fsm.last_error,
        }
        self._state_pub.publish(String(data=json.dumps(payload)))

    def _step_once(self) -> MissionState:
        prev = self.fsm.state
        nxt = self.fsm.advance(condition_ok=True)
        if nxt != prev:
            if nxt in (MissionState.PICK_NEEDLE, MissionState.REGRASP_NEEDLE) and self._attach_cli.service_is_ready():
                self._attach_cli.call_async(SetBool.Request(data=True))
            elif nxt in (MissionState.REPOSITION_NEEDLE, MissionState.DEPOSIT_NEEDLE) and self._attach_cli.service_is_ready():
                self._attach_cli.call_async(SetBool.Request(data=False))
            self._emit_episode_event('TRANSITION')
        self._publish_state()
        return nxt

    def _on_tick(self) -> None:
        if self.fsm.check_timeout():
            self._emit_episode_event('TIMEOUT_ERROR')
        elif self._auto_advance and self.fsm.state not in (
            MissionState.MISSION_COMPLETE, MissionState.ERROR_RECOVERY
        ):
            self._step_once()
            return
        self._publish_state()

    def _srv_step(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        nxt = self._step_once()
        res.success = nxt != MissionState.ERROR_RECOVERY
        res.message = f'Current state: {int(nxt):02d}_{nxt.name}'
        return res

    def _srv_approve(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.fsm.operator_approve()
        self._publish_state()
        res.success = True
        res.message = 'Operator approval recorded.'
        return res

    def _srv_abort(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.fsm.operator_abort('Operator service interrupt')
        self._emit_episode_event('OPERATOR_ABORT')
        self._publish_state()
        res.success = True
        res.message = 'Motion halted -> entered 19_ERROR_RECOVERY.'
        return res

    def _srv_recover(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self.fsm.operator_recover()
        if ok:
            self._emit_episode_event('RECOVERED')
        self._publish_state()
        res.success = ok
        res.message = msg
        return res


def main() -> None:
    rclpy.init()
    node = MissionFSMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
