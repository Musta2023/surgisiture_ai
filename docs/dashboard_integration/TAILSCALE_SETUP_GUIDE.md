# SURGISUTURE AI — Tailscale Network-Independent Configuration Guide

Tailscale provides a private, end-to-end encrypted WireGuard overlay network between the NVIDIA Jetson Nano and the Remote Dashboard PC so both computers remain stably addressable across Wi-Fi changes, mobile hotspots, or institutional networks — with **zero public router port forwarding**.

---

## 1. Current Verified Jetson Nano Tailscale Status

Audited on this Jetson Nano (`team`):

- **Tailscale Version**: `1.104.7` (`/usr/bin/tailscale`)
- **Backend State**: `Running`
- **Jetson MagicDNS Name**: `team.taild68166.ts.net` (short name: `team`)
- **Jetson Stable Tailscale IPv4**: `100.107.26.55`
- **Observed Online Peers on Tailnet**:
  - `elite-one-7.taild68166.ts.net` (`100.94.87.67`, Windows)
  - `spark-20d1.taild68166.ts.net` (`100.75.244.79`, Linux)

*(Rename the Dashboard PC or assign a stable MagicDNS name such as `surgisuture-dashboard` in the Tailscale Admin Console, or set `DASHBOARD_BASE_URL` directly to the Dashboard PC's MagicDNS name / `100.x.y.z` IP.)*

---

## 2. Setup on Both Machines

### A. NVIDIA Jetson Nano (already installed)

1. Verify Tailscale daemon is enabled at boot and connected:
   ```bash
   sudo systemctl enable --now tailscaled
   tailscale status
   tailscale ip -4
   ```
2. Verify MagicDNS is enabled in the Tailscale Admin Console (`DNS -> MagicDNS: Enabled`).
3. Keep ROS 2 DDS strictly local so DDS/RTPS ports are never exposed on LAN or Tailnet:
   ```bash
   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   ```
4. Configure `/etc/surgisuture/dashboard_bridge.env` (never hardcode `192.168.x.x`):
   ```bash
   DASHBOARD_BASE_URL=http://<DASHBOARD_MAGICDNS_OR_100_IP>:8000
   DASHBOARD_WS_URL=ws://<DASHBOARD_MAGICDNS_OR_100_IP>:8000/ws/twin
   JETSON_API_HOST=0.0.0.0
   JETSON_API_PORT=8000
   JETSON_API_TOKEN=<strong-random-secret>
   REQUIRE_API_AUTH=true
   REQUIRE_TAILSCALE_SOURCE=true
   ```
   *(When `REQUIRE_TAILSCALE_SOURCE=true`, the Jetson FastAPI command server rejects all HTTP requests whose source IP is outside `100.64.0.0/10`, `fd7a:115c:a1e0::/48`, or `127.0.0.1`/`::1`.)*

### B. Remote Dashboard PC (Windows / Linux / macOS)

1. Install Tailscale and sign into the **same Tailnet** (or share the node cleanly via Tailscale Node Sharing / ACLs).
2. Ensure the Dashboard FastAPI backend listens on the Tailscale interface (or `0.0.0.0:8000`) and allow inbound TCP port `8000` **strictly on the Tailscale interface** in the OS firewall:
   - **Linux (`ufw`)**:
     ```bash
     sudo ufw allow in on tailscale0 to any port 8000 proto tcp
     ```
   - **Windows PowerShell (Admin)**:
     ```powershell
     New-NetFirewallRule -DisplayName "SurgiSuture Dashboard Tailscale 8000" `
       -Direction Inbound -InterfaceAlias "Tailscale" -Protocol TCP -LocalPort 8000 -Action Allow
     ```
3. Point the Dashboard backend's Jetson command target to the Jetson's stable MagicDNS name or Tailscale IP:
   - `http://team.taild68166.ts.net:8000` (or `http://100.107.26.55:8000`)
   - Configure the Dashboard to send `Authorization: Bearer <JETSON_API_TOKEN>` when calling `POST /execute_stitch` and `POST /stop`.

---

## 3. Optional HTTPS / WSS Encryption (TLS inside Tailnet)

While Tailscale already encrypts all packets with WireGuard, if your deployment requires application-layer HTTPS/WSS (e.g., browser mixed-content policies):

1. Enable HTTPS Certificates in the Tailscale Admin Console.
2. On the Dashboard PC, proxy port 8000 over HTTPS with `tailscale serve`:
   ```bash
   tailscale serve --bg http://127.0.0.1:8000
   ```
3. Update Jetson env variables (the bridge natively supports `https://` and `wss://`):
   ```bash
   DASHBOARD_BASE_URL=https://<dashboard-node>.<tailnet>.ts.net
   DASHBOARD_WS_URL=wss://<dashboard-node>.<tailnet>.ts.net/ws/twin
   ```

---

## 4. Tailscale ACL Hardening (Recommended)

Restrict access inside the Tailscale ACL policy so ONLY the Dashboard PC and Jetson can reach TCP port `8000` on each other:

```json
{
  "acls": [
    {
      "action": "accept",
      "src": ["tag:surgisuture-jetson"],
      "dst": ["tag:surgisuture-dashboard:8000"]
    },
    {
      "action": "accept",
      "src": ["tag:surgisuture-dashboard"],
      "dst": ["tag:surgisuture-jetson:8000"]
    }
  ]
}
```

---

## 5. Phase 2, 3 & 9 Connectivity and Wi-Fi Roaming Verification

1. **Test Tailscale, DNS, HTTP, and WS handshake without moving hardware**:
   ```bash
   DASHBOARD_BASE_URL=http://<dashboard-host>:8000 \
     python3 /home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/check_dashboard_network.py
   ```
2. **Fetch & audit live Dashboard OpenAPI contract**:
   ```bash
   DASHBOARD_BASE_URL=http://<dashboard-host>:8000 \
     python3 /home/team/surgisuture_ws/src/surgisuture_dashboard_bridge/scripts/fetch_dashboard_openapi.py \
       --out /tmp/dashboard_openapi.json
   ```
3. **Phase 9 Wi-Fi Roaming Test**:
   - Switch either the Jetson or the Dashboard PC to a different Wi-Fi network / mobile hotspot.
   - Verify local 50 Hz Master–Slave teleoperation on the Jetson experiences **zero interruption**.
   - Verify `WebSocketTwinClient` automatically reconnects with bounded exponential backoff (`0.5 s .. 15 s`) and resumes 20 Hz `/ws/twin` synchronization once Tailscale re-establishes WireGuard peer reachability.
