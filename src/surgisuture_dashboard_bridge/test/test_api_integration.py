"""FastAPI command server integration tests (POST /execute_stitch, POST /stop, Auth, Tailscale)."""

import asyncio
from typing import Tuple

import httpx
import pytest

from surgisuture_dashboard_bridge.command_server import (
    create_command_app,
    is_authorized_tailscale_ip,
)
from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.ros2_execution_adapter import (
    ROS2ExecutionAdapter,
    SimulationActionOutcome,
)
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter

SAMPLE_STITCH_REQ = {
    'run_id': 'run-20261215120000-test1',
    'stitch_id': 1,
    'entry': {'x_m': 0.21, 'y_m': 0.18, 'z_m': 0.02},
    'exit': {'x_m': 0.25, 'y_m': 0.18, 'z_m': 0.02},
}


def test_tailscale_ip_allowlist() -> None:
    assert is_authorized_tailscale_ip('100.107.26.55') is True
    assert is_authorized_tailscale_ip('100.94.87.67') is True
    assert is_authorized_tailscale_ip('127.0.0.1') is True
    assert is_authorized_tailscale_ip('::1') is True
    assert is_authorized_tailscale_ip('fd7a:115c:a1e0::1') is True
    assert is_authorized_tailscale_ip('192.168.1.42') is False
    assert is_authorized_tailscale_ip('10.0.0.5') is False
    assert is_authorized_tailscale_ip('8.8.8.8') is False


def test_command_auth_fail_closed_and_token_verification() -> None:
    async def _scenario() -> None:
        # 1. Empty token with require_api_auth=True MUST fail closed (503)
        cfg_empty = BridgeConfig(require_api_auth=True, jetson_api_token='')
        health = CommunicationHealthMonitor()
        stop_ad = ROS2StopAdapter(cfg_empty, health)
        exec_ad = ROS2ExecutionAdapter(cfg_empty, health, stop_ad)
        app_empty = create_command_app(cfg_empty, health, stop_ad, exec_ad)

        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app_empty), base_url='http://testserver'
        ) as client:
            r = await client.post('/stop', json={'reason': 'test'})
            assert r.status_code == 503

        # 2. Configured token -> 401 when missing/wrong, allowed with Bearer or X-API-Key
        cfg = BridgeConfig(require_api_auth=True, jetson_api_token='super-secret-token')
        stop_ad2 = ROS2StopAdapter(cfg, health)
        exec_ad2 = ROS2ExecutionAdapter(cfg, health, stop_ad2)
        app = create_command_app(cfg, health, stop_ad2, exec_ad2)

        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url='http://testserver'
        ) as client:
            assert (await client.get('/health')).status_code == 200
            assert (await client.post('/stop', json={'reason': 'test'})).status_code == 401
            assert (
                await client.post(
                    '/stop',
                    json={'reason': 'test'},
                    headers={'Authorization': 'Bearer wrong'},
                )
            ).status_code == 401

            # Valid Bearer token passes auth, reaches physical commissioning guard (409)
            r_exec = await client.post(
                '/execute_stitch',
                json=SAMPLE_STITCH_REQ,
                headers={'Authorization': 'Bearer super-secret-token'},
            )
            assert r_exec.status_code == 409
            body = r_exec.json()
            assert body['ok'] is False
            assert body['statut'] == 'refuse_commissioning_3dof'
            assert body['erreur_cible_mm'] is None  # Never fabricated!

            # Valid X-API-Key also works
            r_status = await client.get('/status', headers={'X-API-Key': 'super-secret-token'})
            assert r_status.status_code == 200

    asyncio.run(_scenario())


def test_stop_endpoint_requires_real_confirmation_and_preserves_gravity_hold() -> None:
    async def _scenario() -> None:
        cfg = BridgeConfig(
            robot_mode='physical_3dof',
            execution_mode='disabled',
            stop_strategy='hold_pose',
            stop_confirm_timeout_s=0.4,
            require_api_auth=True,
            jetson_api_token='tok',
        )
        health = CommunicationHealthMonitor()
        pause_calls = 0

        stop_ad: ROS2StopAdapter

        async def _pause_cb() -> Tuple[bool, str]:
            nonlocal pause_calls
            pause_calls += 1
            # Simulate hardware_safety_manager transitioning TELEOPERATION -> PAUSED (holding J2/J3!)
            stop_ad.update_safety_state(
                state_name='PAUSED',
                motion_permitted=False,
                software_estop=False,
                hardware_estop=False,
                armed_mask=7,
            )
            stop_ad.update_slave_motion_state('PAUSED', armed_mask=7, max_abs_vel_deg_s=0.1)
            return True, 'Motion paused (holding current pose)'

        # Case A: Offline / no ROS 2 safety feedback -> MUST NOT confirm arret_confirme=True!
        stop_offline = ROS2StopAdapter(cfg, health)
        exec_offline = ROS2ExecutionAdapter(cfg, health, stop_offline)
        app_offline = create_command_app(cfg, health, stop_offline, exec_offline)
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app_offline), base_url='http://testserver'
        ) as client:
            r = await client.post(
                '/stop',
                json={'reason': "Arrêt demandé par l'opérateur"},
                headers={'Authorization': 'Bearer tok'},
            )
            assert r.status_code == 503
            assert r.json() == {'ok': False, 'arret_confirme': False}

        # Case B: Live active TELEOPERATION -> hold_pose pauses safely & confirms arret_confirme=True
        stop_ad = ROS2StopAdapter(cfg, health, pause_teleop_fn=_pause_cb)
        stop_ad.update_safety_state('TELEOPERATION', motion_permitted=True, software_estop=False, hardware_estop=False, armed_mask=7)
        stop_ad.update_slave_motion_state('TELEOPERATION', armed_mask=7, max_abs_vel_deg_s=10.0)
        exec_ad = ROS2ExecutionAdapter(cfg, health, stop_ad)
        app = create_command_app(cfg, health, stop_ad, exec_ad)

        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url='http://testserver'
        ) as client:
            r1 = await client.post(
                '/stop',
                json={'reason': "Arrêt demandé par l'opérateur"},
                headers={'Authorization': 'Bearer tok'},
            )
            assert r1.status_code == 200
            assert r1.json() == {'ok': True, 'arret_confirme': True}
            assert pause_calls == 1
            assert stop_ad.stop_latched is True

            # Idempotent second call succeeds cleanly
            r2 = await client.post(
                '/stop',
                json={'reason': "Arrêt demandé par l'opérateur"},
                headers={'Authorization': 'Bearer tok'},
            )
            assert r2.status_code == 200
            assert r2.json() == {'ok': True, 'arret_confirme': True}
            assert pause_calls == 2

    asyncio.run(_scenario())


def test_simulation_mode_execution_and_duplicate_guard_and_stop_latch() -> None:
    async def _scenario() -> None:
        cfg = BridgeConfig(
            robot_mode='simulation',
            execution_mode='simulation',
            require_api_auth=True,
            jetson_api_token='sim-tok',
            stop_confirm_timeout_s=0.3,
        )
        health = CommunicationHealthMonitor()

        async def _abort_sim(_reason: str) -> Tuple[bool, str]:
            stop_ad.update_sim_mission_state(halted=True)
            return True, 'Aborted sim mission'

        async def _sim_dispatch(_req, _timeout_s: float) -> SimulationActionOutcome:
            await asyncio.sleep(0.05)
            return SimulationActionOutcome(
                accepted=True,
                succeeded=True,
                collision=False,
                erreur_cible_mm=0.31,
                erreur_passage_mm=0.22,
                opening_before_mm=3.5,
            )

        stop_ad = ROS2StopAdapter(cfg, health, abort_sim_fn=_abort_sim)
        exec_ad = ROS2ExecutionAdapter(cfg, health, stop_ad, sim_action_dispatch_fn=_sim_dispatch)
        app = create_command_app(cfg, health, stop_ad, exec_ad)
        hdrs = {'Authorization': 'Bearer sim-tok'}

        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url='http://testserver'
        ) as client:
            # 1. Valid simulation stitch execution succeeds with real duration
            r1 = await client.post('/execute_stitch', json=SAMPLE_STITCH_REQ, headers=hdrs)
            assert r1.status_code == 200
            body = r1.json()
            assert body['ok'] is True
            assert body['statut'] == 'termine'
            assert body['collision'] is False
            assert body['arret_confirme'] is True
            assert body['duree_s'] >= 0.04

            # 2. Duplicate (run_id, stitch_id) is rejected!
            r_dup = await client.post('/execute_stitch', json=SAMPLE_STITCH_REQ, headers=hdrs)
            assert r_dup.status_code == 409
            assert r_dup.json()['statut'] == 'duplique_refuse'

            # 3. After /stop, subsequent execution requests are refused (no auto-resume!)
            r_stop = await client.post('/stop', json={'reason': 'Operator stop'}, headers=hdrs)
            assert r_stop.status_code == 200
            assert r_stop.json() == {'ok': True, 'arret_confirme': True}

            r_after = await client.post(
                '/execute_stitch',
                json={**SAMPLE_STITCH_REQ, 'stitch_id': 2},
                headers=hdrs,
            )
            assert r_after.status_code == 409
            assert r_after.json()['statut'] == 'refuse_arret_actif'

    asyncio.run(_scenario())
