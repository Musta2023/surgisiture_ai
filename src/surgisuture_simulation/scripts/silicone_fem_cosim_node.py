#!/usr/bin/env python3
"""ROS 2 Gazebo–FEM Co-Simulation Bridge & Real-Time 3D Tetrahedral Silicone Solver Node.

Physics Ownership:
  - Gazebo Harmonic owns robot dynamics, holders, and needle grasp.
  - This 3D Tetrahedral FEM node owns deformable silicone pad mechanics, indentation,
    puncture threshold, cutting/sliding friction, 6-axis reaction wrench, and deformed mesh.

Topics:
  Subscribes: /suturing/needle_pose (PoseStamped), /suturing/needle_attached (Bool)
  Publishes:
    - /cosim/reaction_wrench       (geometry_msgs/WrenchStamped)
    - /cosim/interaction_state     (std_msgs/String JSON)
    - /cosim/deformed_silicone_mesh (visualization_msgs/Marker TRIANGLE_LIST)
    - /cosim/reaction_force_marker (visualization_msgs/Marker ARROW)
    - /suturing/contact_state      (std_msgs/String JSON — authoritative FEM contact)
"""

import json
import os
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, WrenchStamped
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

_SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
for _cand in (
    os.path.join(os.path.dirname(_SCRIPT_DIR), 'surgisuture_simulation'),
    os.path.join(get_package_share_directory('surgisuture_simulation'), 'python'),
):
    if os.path.isdir(_cand) and _cand not in sys.path:
        sys.path.insert(0, _cand)

from silicone_fem_engine import SiliconeFEMEngine  # noqa: E402


def _quat_rotate(q, v):
    """Rotate 3D vector v by quaternion q = [x, y, z, w]."""
    qx, qy, qz, qw = q
    u = np.array([qx, qy, qz], dtype=np.float64)
    return v + 2.0 * np.cross(u, np.cross(u, v) + qw * v)


class SiliconeFEMCoSimNode(Node):
    def __init__(self) -> None:
        super().__init__('silicone_fem_cosim_node')
        sim_share = get_package_share_directory('surgisuture_simulation')
        default_cfg = os.path.join(sim_share, 'config', 'deformable_silicone_fem.yaml')
        default_mesh = os.path.join(
            sim_share, 'models', 'silicone_skin', 'fem', 'silicone_pad_incised.npz'
        )
        self.declare_parameter('fem_config', default_cfg)
        self.declare_parameter('mesh_npz', default_mesh)
        self.declare_parameter('rate_hz', 25.0)

        with open(str(self.get_parameter('fem_config').value), 'r', encoding='utf-8') as f:
            cfg = yaml.safe_load(f)['silicone_fem']

        self._engine = SiliconeFEMEngine(str(self.get_parameter('mesh_npz').value), cfg)
        self._dt = 1.0 / max(5.0, float(self.get_parameter('rate_hz').value))
        self._support_cfg = cfg.get('tissue_support_coupling', {})

        # Needle tip & tangent in needle_link local frame (R=16 mm, phi=+75 deg)
        self._tip_local = np.array([0.0, 0.015608, -0.003520], dtype=np.float64)
        self._tan_local = np.array([0.0, 0.258819, 0.965926], dtype=np.float64)

        self._latest_origin = np.array([0.310, 0.165, 0.106], dtype=np.float64)
        self._latest_quat = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        self._latest_tip_xyz = np.array([0.310, 0.1806, 0.1025], dtype=np.float64)
        self._latest_tip_tan = np.array([0.0, 0.2588, 0.9659], dtype=np.float64)
        self._contact_events = 0
        self._was_in_contact = False
        self._tick_count = 0

        self.create_subscription(PoseStamped, '/suturing/needle_pose', self._on_needle_pose, 20)
        self.create_subscription(Bool, '/suturing/needle_attached', self._on_attached, 10)

        self._wrench_pub = self.create_publisher(WrenchStamped, '/cosim/reaction_wrench', 10)
        self._state_pub = self.create_publisher(String, '/cosim/interaction_state', 10)
        self._emergence_pub = self.create_publisher(String, '/cosim/emergence_state', 10)
        self._gz_support_pub = self.create_publisher(String, '/cosim/gz/tissue_support_state', 10)
        self._contact_pub = self.create_publisher(String, '/suturing/contact_state', 10)
        self._mesh_pub = self.create_publisher(Marker, '/cosim/deformed_silicone_mesh', 5)
        self._arrow_pub = self.create_publisher(Marker, '/cosim/reaction_force_marker', 10)
        self.create_service(Trigger, '/cosim/reset_fem', self._srv_reset)

        self._timer = self.create_timer(self._dt, self._on_timer)
        self.get_logger().info(
            f'SiliconeFEMCoSimNode active ({self._engine.n_nodes} nodes, '
            f'{len(self._engine.tets)} tets, E={self._engine.E/1e3:.0f} kPa, '
            f'F_puncture={self._engine.f_puncture:.2f} N)'
        )

    def _on_needle_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        quat = [q.x, q.y, q.z, q.w]
        if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) < 1e-6:
            quat = [0.0, 0.0, 0.0, 1.0]
        origin = np.array([p.x, p.y, p.z], dtype=np.float64)
        self._latest_origin = origin
        self._latest_quat = np.array(quat, dtype=np.float64)
        self._latest_tip_xyz = origin + _quat_rotate(quat, self._tip_local)
        self._latest_tip_tan = _quat_rotate(quat, self._tan_local)

    def _on_attached(self, _msg: Bool) -> None:
        pass

    def _srv_reset(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._engine.reset()
        res.success = True
        res.message = '3D FEM silicone state reset.'
        return res

    def _on_timer(self) -> None:
        now = self.get_clock().now().to_msg()
        res = self._engine.step(
            self._latest_tip_xyz,
            self._latest_tip_tan,
            self._dt,
            needle_origin=self._latest_origin,
            needle_quat=self._latest_quat,
        )
        em = self._engine.evaluate_needle_emergence(
            self._latest_origin, self._latest_quat, res.deformed_nodes
        )
        self._tick_count += 1

        # Push live bidirectional tissue-support state to 1 kHz Gazebo SiliconeTissueSupportSystem plugin
        min_emb_mm = float(self._support_cfg.get('min_embedded_arc_for_support_m', 0.006)) * 1000.0
        support_active = (
            1.0 if (self._engine.punctured or self._engine.shaft_embedded) and (em['embedded_arc_mm'] >= min_emb_mm)
            else 0.0
        )
        sup_csv = (
            f"{support_active:.1f},{em['local_deformed_surface_z_m']:.5f},"
            f"{float(self._support_cfg.get('k_trans_n_m', 115.0)):.2f},"
            f"{float(self._support_cfg.get('c_trans_ns_m', 1.65)):.3f},"
            f"{float(self._support_cfg.get('k_rot_nm_rad', 0.025)):.5f},"
            f"{float(self._support_cfg.get('c_rot_nms_rad', 0.00035)):.6f},"
            f"{float(self._support_cfg.get('f_slide_yield_n', 0.45)):.3f},"
            f"{float(self._support_cfg.get('tau_slide_yield_nm', 0.006)):.5f}"
        )
        self._gz_support_pub.publish(String(data=sup_csv))
        em['tissue_support_engaged'] = bool(support_active >= 0.5)
        self._emergence_pub.publish(String(data=json.dumps(em)))

        if res.in_contact and not self._was_in_contact:
            self._contact_events += 1
        self._was_in_contact = res.in_contact

        # 1. Publish 6-axis reaction wrench
        w = WrenchStamped()
        w.header.stamp = now
        w.header.frame_id = 'world'
        w.wrench.force.x = float(res.reaction_force_n[0])
        w.wrench.force.y = float(res.reaction_force_n[1])
        w.wrench.force.z = float(res.reaction_force_n[2])
        w.wrench.torque.x = float(res.reaction_torque_nm[0])
        w.wrench.torque.y = float(res.reaction_torque_nm[1])
        w.wrench.torque.z = float(res.reaction_torque_nm[2])
        self._wrench_pub.publish(w)

        # 2. Publish rich co-sim interaction state & authoritative /suturing/contact_state
        f_mag = float(np.linalg.norm(res.reaction_force_n))
        state_payload = {
            'regime': res.regime,
            'in_contact': res.in_contact,
            'punctured': res.punctured,
            'puncture_count': self._engine.puncture_count,
            'exit_count': self._engine.exit_count,
            'needle_tip_xyz_m': [round(float(v), 5) for v in self._latest_tip_xyz],
            'indentation_depth_mm': res.indentation_depth_mm,
            'penetration_depth_mm': res.penetration_depth_mm,
            'reaction_force_n': [round(float(v), 4) for v in res.reaction_force_n],
            'reaction_force_mag_n': round(f_mag, 4),
            'max_deformation_mm': res.max_deformation_mm,
            'incision_opening_mm': res.incision_opening_mm,
            'local_deformed_surface_z_m': em['local_deformed_surface_z_m'],
            'emerged_exit_arc_mm': em['emerged_exit_arc_mm'],
            'embedded_arc_mm': em['embedded_arc_mm'],
            'tip_emerged_sufficiently': em['tip_emerged_sufficiently'],
            'tissue_support_stable': em['tissue_support_stable'],
            'all_needle_extracted': em['all_needle_extracted'],
            'solver_time_ms': res.solver_time_ms,
            'contact_event_count': self._contact_events,
            'distance_to_surface_mm': round((self._latest_tip_xyz[2] - self._engine.z_top) * 1000.0, 3),
            'source': '3d_tetrahedral_fem_cosim',
        }
        s = json.dumps(state_payload)
        self._state_pub.publish(String(data=s))
        self._contact_pub.publish(String(data=s))

        # 3. Publish reaction force vector arrow (RViz2)
        arr = Marker()
        arr.header.stamp = now
        arr.header.frame_id = 'world'
        arr.ns = 'fem_reaction_force'
        arr.id = 0
        arr.type = Marker.ARROW
        arr.action = Marker.ADD
        p0 = Point(x=float(self._latest_tip_xyz[0]), y=float(self._latest_tip_xyz[1]), z=float(self._latest_tip_xyz[2]))
        scale_m_per_n = 0.035  # 1 N -> 35 mm arrow
        p1 = Point(
            x=float(self._latest_tip_xyz[0] + res.reaction_force_n[0] * scale_m_per_n),
            y=float(self._latest_tip_xyz[1] + res.reaction_force_n[1] * scale_m_per_n),
            z=float(self._latest_tip_xyz[2] + res.reaction_force_n[2] * scale_m_per_n),
        )
        arr.points = [p0, p1]
        arr.scale.x = 0.002
        arr.scale.y = 0.004
        arr.scale.z = 0.005
        arr.color = ColorRGBA(r=1.0, g=0.2, b=0.1, a=0.95 if f_mag > 0.05 else 0.0)
        self._arrow_pub.publish(arr)

        # 4. Publish deformed silicone top surface mesh at ~8 Hz (colored by displacement magnitude)
        if self._tick_count % 3 == 0:
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = 'world'
            m.ns = 'fem_silicone_surface'
            m.id = 0
            m.type = Marker.TRIANGLE_LIST
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 1.0
            pts, cols = [], []
            def_n = res.deformed_nodes
            dmag = res.nodal_disp_mag
            for tri in self._engine.top_tris:
                for nid in tri:
                    x, y, z = def_n[nid]
                    pts.append(Point(x=float(x), y=float(y), z=float(z)))
                    # Color map: skin-tone (0 mm) -> bright orange/red (4 mm deformation)
                    t = min(1.0, float(dmag[nid]) / 0.004)
                    cols.append(ColorRGBA(
                        r=float(0.88 + 0.12 * t),
                        g=float(0.62 * (1.0 - 0.75 * t)),
                        b=float(0.54 * (1.0 - 0.90 * t)),
                        a=1.0,
                    ))
            m.points = pts
            m.colors = cols
            self._mesh_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = SiliconeFEMCoSimNode()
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
