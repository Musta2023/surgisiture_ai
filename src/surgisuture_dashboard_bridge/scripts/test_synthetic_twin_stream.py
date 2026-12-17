#!/usr/bin/env python3
"""Phase 4 / Step 5 Validation Tool — Explicitly Labeled Synthetic Joint Streamer.

Supports BOTH `/ws/robot` (`type="joints"`, `unit="rad"|"deg"`) and legacy
`/ws/twin` (`type="twin_pose"`, `joints_deg`) without moving any physical robot.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import sys
import time

import httpx
from websockets.asyncio.client import connect as ws_connect

from surgisuture_dashboard_bridge.schemas import (
    RestJointsIngestPayload,
    RobotJointsMessage,
    RobotJointsPayload,
    SurgiSnapshotSummary,
    TwinPoseMessage,
    TwinPosePayload,
    utc_now_iso,
)


def _build_6dof_demo_sequence(rate_hz: float) -> list[tuple[str, list[float], float]]:
    """Build an explicitly labeled synthetic 6-DOF + Gripper showcase (in degrees, gripper 0..1).

    Cycles each joint individually (J1..J6) within joint_limits.yaml bounds, then cycles
    the gripper (0.0 -> 1.0 -> 0.0), then runs a combined smooth 6-DOF + gripper wave
    returning cleanly to [0, 0, 0, 0, 0, 0] and gripper=0.0.
    """
    frames: list[tuple[str, list[float], float]] = []
    hz = max(1.0, float(rate_hz))

    single_joint_specs = [
        ('J1 (base_yaw ±45°)', 0, 45.0, 3.5),
        ('J2 (shoulder_pitch ±35°)', 1, 35.0, 3.5),
        ('J3 (elbow_pitch ±40°)', 2, 40.0, 3.5),
        ('J4 (forearm_roll ±50°)', 3, 50.0, 3.5),
        ('J5 (wrist_pitch ±40°)', 4, 40.0, 3.5),
        ('J6 (wrist_roll ±60°)', 5, 60.0, 3.5),
    ]
    for label, idx, amp_deg, dur_s in single_joint_specs:
        n = max(1, int(round(dur_s * hz)))
        for i in range(n):
            u = i / float(n)
            deg = [0.0] * 6
            deg[idx] = round(amp_deg * math.sin(2.0 * math.pi * u), 2)
            frames.append((label, deg, 0.0))

    # Stage 7: Gripper open/close (2 full smooth cycles)
    n_grip = max(1, int(round(4.0 * hz)))
    for i in range(n_grip):
        u = i / float(n_grip)
        grip = round(0.5 * (1.0 - math.cos(4.0 * math.pi * u)), 4)
        frames.append(('Gripper (0.0 -> 1.0 -> 0.0)', [0.0] * 6, grip))

    # Stage 8: Combined 6-DOF + Gripper smooth showcase (windowed so start & end are exact 0)
    n_comb = max(1, int(round(5.0 * hz)))
    for i in range(n_comb):
        u = i / float(n_comb)
        env = math.sin(math.pi * u)  # Smooth 0 -> 1 -> 0 envelope
        deg = [
            round(env * 35.0 * math.sin(2.0 * math.pi * u), 2),
            round(env * 25.0 * math.sin(2.0 * math.pi * u + 0.5), 2),
            round(env * 30.0 * math.sin(2.0 * math.pi * u + 1.0), 2),
            round(env * 40.0 * math.sin(4.0 * math.pi * u), 2),
            round(env * 30.0 * math.sin(2.0 * math.pi * u + 1.5), 2),
            round(env * 50.0 * math.sin(4.0 * math.pi * u), 2),
        ]
        grip = round(env * 0.5 * (1.0 - math.cos(4.0 * math.pi * u)), 4)
        frames.append(('Combined J1..J6 + Gripper', deg, grip))

    # Final exact neutral hold (0.5 s)
    for _ in range(max(1, int(round(0.5 * hz)))):
        frames.append(('Return to neutral [0..0]', [0.0] * 6, 0.0))

    return frames


def _build_4dof_demo_sequence(rate_hz: float) -> list[tuple[str, list[float], float]]:
    """Build an explicitly labeled synthetic 4-DOF [J1, J2, J3, J6] + Gripper showcase.

    Permanently removed joints J4 and J5 remain STRICTLY STATIC at 0.0 deg in the 6-element
    compatibility array `[J1, J2, J3, 0.0, 0.0, J6]` — NEVER generating artificial J4/J5 motion!
    """
    frames: list[tuple[str, list[float], float]] = []
    hz = max(1.0, float(rate_hz))

    single_joint_specs = [
        ('J1 (base_yaw ±45°)', 0, 45.0, 3.0),
        ('J2 (shoulder_pitch ±35°)', 1, 35.0, 3.0),
        ('J3 (elbow_pitch ±40°)', 2, 40.0, 3.0),
        ('J6 (end_effector_roll ±60°; J4=J5=0 static)', 5, 60.0, 3.0),
    ]
    for label, idx, amp_deg, dur_s in single_joint_specs:
        n = max(1, int(round(dur_s * hz)))
        for i in range(n):
            u = i / float(n)
            deg = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
            deg[idx] = round(amp_deg * math.sin(2.0 * math.pi * u), 2)
            frames.append((label, deg, 0.0))

    n_grip = max(1, int(round(3.5 * hz)))
    for i in range(n_grip):
        u = i / float(n_grip)
        grip = round(0.5 * (1.0 - math.cos(4.0 * math.pi * u)), 4)
        frames.append(('Gripper (0.0 -> 1.0 -> 0.0; J4=J5=0 static)', [0.0] * 6, grip))

    n_comb = max(1, int(round(4.5 * hz)))
    for i in range(n_comb):
        u = i / float(n_comb)
        env = math.sin(math.pi * u)
        deg = [
            round(env * 35.0 * math.sin(2.0 * math.pi * u), 2),
            round(env * 25.0 * math.sin(2.0 * math.pi * u + 0.5), 2),
            round(env * 30.0 * math.sin(2.0 * math.pi * u + 1.0), 2),
            0.0,  # J4 permanently removed — static compatibility placeholder
            0.0,  # J5 permanently removed — static compatibility placeholder
            round(env * 50.0 * math.sin(4.0 * math.pi * u), 2),
        ]
        grip = round(env * 0.5 * (1.0 - math.cos(4.0 * math.pi * u)), 4)
        frames.append(('Combined 4-DOF [J1,J2,J3,J6] + Gripper', deg, grip))

    for _ in range(max(1, int(round(0.5 * hz)))):
        frames.append(('Return to neutral [0..0]', [0.0] * 6, 0.0))

    return frames


async def run_synthetic_test(args: argparse.Namespace) -> int:
    headers = {'Authorization': f'Bearer {args.token}'} if args.token else None
    period = 1.0 / max(1.0, args.rate_hz)
    ws_url = args.ws_url

    if args.mode == '6dof_demo':
        sequence = _build_6dof_demo_sequence(args.rate_hz)
        total_frames = len(sequence)
    elif args.mode == '4dof_demo':
        sequence = _build_4dof_demo_sequence(args.rate_hz)
        total_frames = len(sequence)
    else:
        total_frames = max(1, int(args.duration_s * args.rate_hz))
        sequence = []
        for i in range(total_frames):
            t = i * period
            j1_deg = round(15.0 * math.sin(2.0 * math.pi * 0.25 * t), 2)
            j2_deg = round(8.0 * math.sin(2.0 * math.pi * 0.20 * t), 2)
            j3_deg = round(6.0 * math.sin(2.0 * math.pi * 0.15 * t), 2)
            sequence.append(('3-DOF synthetic wave', [j1_deg, j2_deg, j3_deg, 0.0, 0.0, 0.0], 0.0))

    print(
        f'[SYNTHETIC TEST] mode={args.mode} protocol={args.protocol} streaming {total_frames} synthetic frames @ '
        f'{args.rate_hz:.1f} Hz ({total_frames / max(1.0, args.rate_hz):.1f}s) to {ws_url} '
        f'(NO physical hardware involved)',
        flush=True,
    )

    tx_count = 0
    rx_count = 0
    rx_types = {}
    ack_ok = 0
    ack_err = 0
    last_snap = None
    t_start = time.monotonic()

    async with ws_connect(ws_url, additional_headers=headers, open_timeout=5.0) as ws:

        async def _reader() -> None:
            nonlocal rx_count, last_snap, ack_ok, ack_err
            async for raw in ws:
                try:
                    parsed = json.loads(raw)
                    if isinstance(parsed, dict):
                        rx_count += 1
                        mtype = str(parsed.get('type', 'snapshot'))
                        rx_types[mtype] = rx_types.get(mtype, 0) + 1
                        if mtype == 'ack':
                            if parsed.get('ok') is True:
                                ack_ok += 1
                            else:
                                ack_err += 1
                        if args.protocol == 'twin':
                            last_snap = SurgiSnapshotSummary.from_raw_snapshot(parsed)
                except Exception:
                    pass

        reader_task = asyncio.create_task(_reader())
        last_stage = ''
        try:
            for stage_label, deg_list, grip in sequence:
                if stage_label != last_stage:
                    print(f'  -> Stage: {stage_label}', flush=True)
                    last_stage = stage_label

                if args.protocol == 'robot':
                    if args.unit == 'rad':
                        pos = [round(math.radians(d), 5) for d in deg_list]
                    else:
                        pos = list(deg_list)
                    msg = RobotJointsMessage(
                        type='joints',
                        payload=RobotJointsPayload(position=pos, unit=args.unit, gripper=grip),
                    )
                else:
                    msg = TwinPoseMessage(
                        type='twin_pose',
                        payload=TwinPosePayload(
                            joints_deg=list(deg_list),
                            gripper=grip,
                            suture_progress=0.0,
                        ),
                    )
                await ws.send(msg.model_dump_json())
                tx_count += 1
                await asyncio.sleep(period)
            await asyncio.sleep(0.25)
        finally:
            reader_task.cancel()
            await asyncio.gather(reader_task, return_exceptions=True)

    elapsed = max(1e-3, time.monotonic() - t_start)
    print(
        f'[SYNTHETIC TEST] WS complete: tx={tx_count} frames ({tx_count / elapsed:.2f} Hz), '
        f'rx={rx_count}, rx_types={rx_types}, ack_ok={ack_ok}, ack_err={ack_err}',
        flush=True,
    )
    if last_snap is not None:
        print(f'[SYNTHETIC TEST] Last SurgiSnapshot summary: {last_snap.model_dump_json()}')

    if args.test_rest_joints:
        rest_url = f'{args.base_url.rstrip("/")}/api/ingest/joints'
        payload = RestJointsIngestPayload(
            position=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            unit='deg',
            gripper=0.0,
            suture_progress=0.0,
            arm_state_label='TEST SYNTHÉTIQUE — Validation contrat JSON (hors matériel)',
            stamp=utc_now_iso(),
        )
        async with httpx.AsyncClient(timeout=4.0) as client:
            resp = await client.post(rest_url, json=payload.model_dump(), headers=headers)
            print(f'[SYNTHETIC TEST] POST {rest_url} -> HTTP {resp.status_code}: {resp.text[:200]}')
            if resp.status_code >= 300:
                return 2

    return 0


def main() -> None:
    parser = argparse.ArgumentParser(description='Synthetic Digital Twin /ws/robot or /ws/twin test.')
    parser.add_argument('--mode', choices=('3dof', '4dof_demo', '6dof_demo'), default='4dof_demo')
    parser.add_argument('--protocol', choices=('robot', 'twin'), default='robot')
    parser.add_argument('--unit', choices=('rad', 'deg'), default='rad')
    parser.add_argument(
        '--ws-url',
        default=os.environ.get('DASHBOARD_ROBOT_WS_URL', 'ws://100.74.181.15:8000/ws/robot'),
    )
    parser.add_argument(
        '--base-url',
        default=os.environ.get('DASHBOARD_BASE_URL', 'http://100.74.181.15:8000'),
    )
    parser.add_argument('--token', default=os.environ.get('DASHBOARD_API_TOKEN', ''))
    parser.add_argument('--rate-hz', type=float, default=20.0)
    parser.add_argument('--duration-s', type=float, default=5.0)
    parser.add_argument('--test-rest-joints', action='store_true')
    args = parser.parse_args()
    sys.exit(asyncio.run(run_synthetic_test(args)))


if __name__ == '__main__':
    main()
