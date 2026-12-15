"""Jetson FastAPI Remote Command Server (POST /execute_stitch, POST /stop).

Acts strictly as an authenticated, Tailscale-friendly HTTP adapter onto the
existing ROS 2 safety & execution adapters. NEVER accesses PCA9685 or ESP32
serial interfaces directly.
"""

from __future__ import annotations

import hmac
import ipaddress
import logging
from typing import Any, Callable, Dict, Optional

from fastapi import Depends, FastAPI, Header, HTTPException, Request, status
from fastapi.responses import JSONResponse

from surgisuture_dashboard_bridge.config import BridgeConfig
from surgisuture_dashboard_bridge.health_monitor import CommunicationHealthMonitor
from surgisuture_dashboard_bridge.ros2_execution_adapter import ROS2ExecutionAdapter
from surgisuture_dashboard_bridge.ros2_stop_adapter import ROS2StopAdapter
from surgisuture_dashboard_bridge.schemas import (
    ExecuteStitchRequest,
    ExecuteStitchResponse,
    StopRequest,
    StopResponse,
)

logger = logging.getLogger(__name__)

# Tailscale CGNAT IPv4 (100.64.0.0/10) and ULA IPv6 (fd7a:115c:a1e0::/48) + loopback
_TAILSCALE_NETS = (
    ipaddress.ip_network('100.64.0.0/10'),
    ipaddress.ip_network('fd7a:115c:a1e0::/48'),
    ipaddress.ip_network('127.0.0.0/8'),
    ipaddress.ip_network('::1/128'),
)


def is_authorized_tailscale_ip(client_host: Optional[str]) -> bool:
    """Return True if client_host belongs to Tailscale CGNAT/ULA or local loopback."""
    if not client_host:
        return False
    if client_host in ('testclient', 'localhost'):
        return True
    try:
        ip = ipaddress.ip_address(client_host)
    except ValueError:
        return False
    return any(ip in net for net in _TAILSCALE_NETS)


def create_command_app(
    config: BridgeConfig,
    health: CommunicationHealthMonitor,
    stop_adapter: ROS2StopAdapter,
    execution_adapter: ROS2ExecutionAdapter,
    extra_status_fn: Optional[Callable[[], Dict[str, Any]]] = None,
) -> FastAPI:
    """Factory building the FastAPI command server app with strict auth & safety guards."""

    app = FastAPI(
        title='SURGISUTURE AI — Jetson ROS 2 Command & Bridge API',
        version='0.1.0',
        description=(
            'Authenticated FastAPI adapter exposing POST /execute_stitch and POST /stop '
            'over Tailscale into the SURGISUTURE AI ROS 2 Jazzy safety architecture.'
        ),
    )

    def _verify_access(
        request: Request,
        authorization: Optional[str] = Header(default=None),
        x_api_key: Optional[str] = Header(default=None),
    ) -> None:
        # 1. Optional Tailscale source network verification
        client_host = request.client.host if request.client else None
        if config.require_tailscale_source and not is_authorized_tailscale_ip(client_host):
            logger.warning('Blocked command request from non-Tailscale IP: %s', client_host)
            raise HTTPException(
                status_code=status.HTTP_403_FORBIDDEN,
                detail='Access restricted to authorized Tailscale network peers.',
            )

        # 2. Application-level Bearer / X-API-Key authentication
        if not config.require_api_auth:
            return

        expected = config.jetson_api_token
        if not expected:
            # Fail CLOSED: if auth is required but token was not configured, refuse commands!
            logger.error('Command rejected: REQUIRE_API_AUTH=true but JETSON_API_TOKEN is empty!')
            raise HTTPException(
                status_code=status.HTTP_503_SERVICE_UNAVAILABLE,
                detail='Jetson command API token not configured; refusing command.',
            )

        supplied: Optional[str] = None
        if authorization:
            parts = authorization.strip().split(' ', 1)
            if len(parts) == 2 and parts[0].lower() == 'bearer':
                supplied = parts[1].strip()
        if supplied is None and x_api_key:
            supplied = x_api_key.strip()

        if not supplied or not hmac.compare_digest(supplied, expected):
            logger.warning('Unauthorized command attempt from %s on %s', client_host, request.url.path)
            raise HTTPException(
                status_code=status.HTTP_401_UNAUTHORIZED,
                detail='Invalid or missing authentication credentials.',
                headers={'WWW-Authenticate': 'Bearer'},
            )

    @app.get('/health')
    async def health_check() -> Dict[str, Any]:
        """Lightweight unauthenticated liveness probe for Tailscale & systemd diagnostics."""
        snap = health.snapshot()
        return {
            'status': 'ok',
            'robot_mode': config.robot_mode,
            'execution_mode': config.execution_mode,
            'stop_strategy': config.stop_strategy,
            'stop_latched': stop_adapter.stop_latched,
            'ws_connected': snap['websocket']['connected'],
            'telemetry_stale': snap['telemetry']['data_stale'],
            'uptime_s': snap['uptime_s'],
        }

    @app.get('/status', dependencies=[Depends(_verify_access)])
    async def detailed_status() -> Dict[str, Any]:
        """Authenticated diagnostic status including WS/REST metrics and joint provenance."""
        payload: Dict[str, Any] = {
            'robot_mode': config.robot_mode,
            'execution_mode': config.execution_mode,
            'stop_strategy': config.stop_strategy,
            'stop_latched': stop_adapter.stop_latched,
            'last_stop_reason': stop_adapter.last_stop_reason,
            'health': health.snapshot(),
        }
        if extra_status_fn is not None:
            payload['bridge'] = extra_status_fn()
        return payload

    @app.post(
        '/execute_stitch',
        response_model=ExecuteStitchResponse,
        dependencies=[Depends(_verify_access)],
    )
    async def execute_stitch(req: ExecuteStitchRequest) -> JSONResponse:
        http_code, resp = await execution_adapter.execute_stitch(req)
        return JSONResponse(status_code=http_code, content=resp.model_dump())

    @app.post(
        '/stop',
        response_model=StopResponse,
        dependencies=[Depends(_verify_access)],
    )
    async def software_stop(req: StopRequest) -> JSONResponse:
        resp = await stop_adapter.request_stop(req.reason)
        http_code = status.HTTP_200_OK if resp.arret_confirme else status.HTTP_503_SERVICE_UNAVAILABLE
        return JSONResponse(status_code=http_code, content=resp.model_dump())

    return app
