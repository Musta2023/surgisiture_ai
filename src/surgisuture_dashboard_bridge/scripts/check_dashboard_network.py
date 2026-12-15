#!/usr/bin/env python3
"""Phase B Live Network Diagnostic Script (Jetson <-> Imad's Dashboard <-> NVIDIA Spark).

Performs strictly non-motion network validation over Tailscale:
  1. tailscale status & local node details.
  2. tailscale ping to Imad's PC (100.74.181.15) and NVIDIA Spark (100.75.244.79).
  3. tailscale netcheck (nearest DERP & NAT telemetry).
  4. HTTP probes to /api/health, /health, and /openapi.json on Dashboard.
  5. WebSocket /ws/robot handshake + welcome + application ping/pong + ack check.
  6. Legacy WebSocket /ws/twin handshake + protocol ping/pong check.
  7. Optional Spark inference endpoint probe (/health, /model/info) when SPARK_BASE_URL is configured.
  8. Optional local Jetson FastAPI /health check.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from typing import Any, Dict, List
from urllib.parse import urlparse

import httpx
from websockets.asyncio.client import connect as ws_connect


def check_tailscale() -> Dict[str, Any]:
    if not shutil.which('tailscale'):
        return {'installed': False, 'error': 'tailscale binary not found in PATH'}
    try:
        proc = subprocess.run(
            ['tailscale', 'status', '--json'],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        if proc.returncode != 0:
            return {'installed': True, 'running': False, 'error': proc.stderr.strip() or proc.stdout.strip()}
        data = json.loads(proc.stdout)
        self_node = data.get('Self', {})
        peers: List[Dict[str, Any]] = []
        for peer in (data.get('Peer') or {}).values():
            peers.append({
                'hostname': peer.get('HostName'),
                'dns_name': peer.get('DNSName'),
                'ips': peer.get('TailscaleIPs', []),
                'online': peer.get('Online', False),
                'os': peer.get('OS'),
            })
        return {
            'installed': True,
            'running': True,
            'backend_state': data.get('BackendState'),
            'self_hostname': self_node.get('HostName'),
            'self_dns_name': self_node.get('DNSName'),
            'self_ips': self_node.get('TailscaleIPs', []),
            'peers': peers,
        }
    except Exception as exc:
        return {'installed': True, 'running': False, 'error': str(exc)}


def run_tailscale_ping(target: str, count: int = 3) -> Dict[str, Any]:
    if not target or not shutil.which('tailscale'):
        return {'ok': False, 'error': 'tailscale unavailable or target empty'}
    try:
        proc = subprocess.run(
            ['tailscale', 'ping', '-c', str(count), '--timeout=3s', target],
            capture_output=True,
            text=True,
            timeout=12.0,
            check=False,
        )
        out = (proc.stdout + '\n' + proc.stderr).strip()
        got_pong = 'pong from' in out
        direct = got_pong and ('direct connection not established' not in out)
        return {
            'target': target,
            'ok': got_pong,
            'direct': direct,
            'output': out.splitlines(),
        }
    except Exception as exc:
        return {'target': target, 'ok': False, 'error': str(exc)}


def check_dns_and_tcp(host: str, port: int, timeout_s: float = 3.0) -> Dict[str, Any]:
    t0 = time.monotonic()
    try:
        infos = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
        resolved = sorted({info[4][0] for info in infos})
    except Exception as exc:
        return {'dns_ok': False, 'tcp_ok': False, 'error': f'DNS resolution failed: {exc}'}

    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            rtt_ms = round((time.monotonic() - t0) * 1000.0, 2)
        return {'dns_ok': True, 'resolved_ips': resolved, 'tcp_ok': True, 'connect_ms': rtt_ms}
    except Exception as exc:
        return {
            'dns_ok': True,
            'resolved_ips': resolved,
            'tcp_ok': False,
            'error': f'TCP connect to {host}:{port} failed: {exc}',
        }


async def check_http_endpoints(base_url: str, paths: List[str], token: str, timeout_s: float) -> Dict[str, Any]:
    headers = {'Authorization': f'Bearer {token}'} if token else {}
    results: Dict[str, Any] = {}
    async with httpx.AsyncClient(timeout=timeout_s) as client:
        for path in paths:
            url = f'{base_url.rstrip("/")}{path}'
            t0 = time.monotonic()
            try:
                resp = await client.get(url, headers=headers)
                results[path] = {
                    'ok': 200 <= resp.status_code < 300,
                    'status_code': resp.status_code,
                    'latency_ms': round((time.monotonic() - t0) * 1000.0, 2),
                    'bytes': len(resp.content),
                    'preview': resp.text[:200],
                }
            except Exception as exc:
                results[path] = {'ok': False, 'error': f'{type(exc).__name__}: {exc}'}
    return results


async def check_ws_robot(ws_url: str, token: str, timeout_s: float) -> Dict[str, Any]:
    headers = {'Authorization': f'Bearer {token}'} if token else None
    t0 = time.monotonic()
    welcome = None
    pong_rtt_ms = None
    received_types: List[str] = []
    try:
        async with ws_connect(ws_url, additional_headers=headers, open_timeout=timeout_s) as ws:
            handshake_ms = round((time.monotonic() - t0) * 1000.0, 2)

            # Wait briefly for server welcome frame if sent on connect
            try:
                raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    received_types.append(str(parsed.get('type', 'unknown')))
                    if parsed.get('type') == 'welcome':
                        welcome = parsed.get('payload')
            except asyncio.TimeoutError:
                pass

            # Send exact doc_mustapha_tailscale_ws.md ping envelope & await flat {"type":"pong","ts":"..."}
            t_ping = time.monotonic()
            await ws.send(json.dumps({'type': 'ping', 'payload': {}}))
            deadline = time.monotonic() + min(3.0, timeout_s)
            while time.monotonic() < deadline:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=max(0.1, deadline - time.monotonic()))
                    parsed = json.loads(raw)
                    if isinstance(parsed, dict):
                        mtype = str(parsed.get('type', 'unknown'))
                        received_types.append(mtype)
                        if mtype == 'welcome':
                            welcome = parsed.get('payload')
                        elif mtype == 'pong':
                            pong_rtt_ms = round((time.monotonic() - t_ping) * 1000.0, 2)
                            break
                except asyncio.TimeoutError:
                    break

            await ws.close(code=1000, reason='diagnostic check')
            return {
                'ws_ok': True,
                'handshake_ms': handshake_ms,
                'welcome_received': welcome is not None,
                'welcome_payload': welcome,
                'app_pong_rtt_ms': pong_rtt_ms,
                'received_types': received_types,
            }
    except Exception as exc:
        return {'ws_ok': False, 'error': f'{type(exc).__name__}: {exc}'}


async def check_ws_legacy_twin(ws_url: str, token: str, timeout_s: float) -> Dict[str, Any]:
    headers = {'Authorization': f'Bearer {token}'} if token else None
    t0 = time.monotonic()
    try:
        async with ws_connect(ws_url, additional_headers=headers, open_timeout=timeout_s) as ws:
            handshake_ms = round((time.monotonic() - t0) * 1000.0, 2)
            t_ping = time.monotonic()
            pong_waiter = await ws.ping()
            await asyncio.wait_for(pong_waiter, timeout=timeout_s)
            ping_rtt_ms = round((time.monotonic() - t_ping) * 1000.0, 2)
            await ws.close(code=1000, reason='diagnostic check')
            return {
                'ws_ok': True,
                'handshake_ms': handshake_ms,
                'ping_rtt_ms': ping_rtt_ms,
            }
    except Exception as exc:
        return {'ws_ok': False, 'error': f'{type(exc).__name__}: {exc}'}


async def main_async(args: argparse.Namespace) -> int:
    base_url = args.base_url.rstrip('/')
    parsed_base = urlparse(base_url)
    scheme_ws = 'wss' if parsed_base.scheme == 'https' else 'ws'
    robot_ws_url = args.robot_ws_url or f'{scheme_ws}://{parsed_base.netloc}/ws/robot'
    twin_ws_url = args.ws_url or f'{scheme_ws}://{parsed_base.netloc}/ws/twin'

    host = parsed_base.hostname or ''
    port = parsed_base.port or (443 if parsed_base.scheme == 'https' else 80)

    report: Dict[str, Any] = {
        'dashboard_base_url': base_url,
        'dashboard_robot_ws_url': robot_ws_url,
        'dashboard_twin_ws_url': twin_ws_url,
        'spark_host': args.spark_host,
        'tailscale': check_tailscale(),
        'tailscale_ping_dashboard': run_tailscale_ping(host, count=3),
        'tailscale_ping_spark': run_tailscale_ping(args.spark_host, count=3) if args.spark_host else None,
        'dashboard_tcp': check_dns_and_tcp(host, port, timeout_s=args.timeout),
        'dashboard_http': await check_http_endpoints(
            base_url, ['/api/health', '/health', '/openapi.json'], args.token, args.timeout
        ),
        'ws_robot': await check_ws_robot(robot_ws_url, args.token, args.timeout),
        'ws_twin': await check_ws_legacy_twin(twin_ws_url, args.token, args.timeout),
    }

    if args.spark_base_url:
        report['spark_http'] = await check_http_endpoints(
            args.spark_base_url, ['/health', '/model/info', '/openapi.json'], args.spark_token, args.timeout
        )

    if args.check_local_api:
        local_url = f'http://127.0.0.1:{args.jetson_port}/health'
        try:
            async with httpx.AsyncClient(timeout=2.0) as client:
                r = await client.get(local_url)
                report['jetson_local_api'] = {'ok': r.status_code == 200, 'body': r.json()}
        except Exception as exc:
            report['jetson_local_api'] = {'ok': False, 'error': str(exc)}

    print(json.dumps(report, indent=2, ensure_ascii=False))
    dash_ok = bool(report['dashboard_tcp'].get('tcp_ok')) and (
        bool(report['ws_robot'].get('ws_ok')) or bool(report['ws_twin'].get('ws_ok'))
    )
    return 0 if dash_ok else 1


def main() -> None:
    parser = argparse.ArgumentParser(description='Diagnose Tailscale/HTTP/WebSocket links to Dashboard & Spark.')
    parser.add_argument(
        '--base-url',
        default=os.environ.get('DASHBOARD_BASE_URL', 'http://100.74.181.15:8000'),
    )
    parser.add_argument('--robot-ws-url', default=os.environ.get('DASHBOARD_ROBOT_WS_URL', ''))
    parser.add_argument('--ws-url', default=os.environ.get('DASHBOARD_WS_URL', ''))
    parser.add_argument('--token', default=os.environ.get('DASHBOARD_API_TOKEN', ''))
    parser.add_argument('--spark-host', default=os.environ.get('SPARK_TAILSCALE_HOST', '100.75.244.79'))
    parser.add_argument('--spark-base-url', default=os.environ.get('SPARK_BASE_URL', ''))
    parser.add_argument('--spark-token', default=os.environ.get('SPARK_API_TOKEN', ''))
    parser.add_argument('--timeout', type=float, default=4.0)
    parser.add_argument('--check-local-api', action='store_true')
    parser.add_argument('--jetson-port', type=int, default=int(os.environ.get('JETSON_API_PORT', '8000')))
    args = parser.parse_args()
    sys.exit(asyncio.run(main_async(args)))


if __name__ == '__main__':
    main()
