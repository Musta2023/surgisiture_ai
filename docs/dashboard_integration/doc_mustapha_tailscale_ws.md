# Communication Tailscale + WebSocket — Imad ↔ Mustapha (`/ws/robot`)

*(Reference document supplied by Imad / Mustapha, archived here for protocol audit traceability.)*

Ce document décrit le protocole WebSocket bidirectionnel mis en place sur la passerelle FastAPI pour connecter le PC ROS 2 / Vision IA de Mustapha au Dashboard SurgiSuture AI via Tailscale.

---

## 1. Architecture Réseau Tailscale

| Machine | IP Tailscale | Rôle | Endpoints |
|---|---|---|---|
| PC Imad (`desktop-d3h1t1j`) | `100.74.181.15` | Serveur FastAPI + Dashboard 3D | `ws://100.74.181.15:8000/ws/robot`<br>`ws://100.74.181.15:8000/ws/twin`<br>`http://100.74.181.15:8000/api/health` |
| PC Mustapha (`spark-20d1`) | `100.75.244.79` | Client ROS 2 + Vision IA (Python) | Se connecte en WebSocket sortant vers `/ws/robot` |

> [!TIP]
> **Pare-feu Windows (PC Imad)** : si Mustapha n'arrive pas à joindre `http://100.74.181.15:8000/api/health`, ouvrir le port **TCP 8000** dans le Pare-feu Windows (PowerShell Admin) :
> ```powershell
> New-NetFirewallRule -DisplayName "SurgiSuture Gateway 8000" -Direction Inbound -Protocol TCP -LocalPort 8000 -Action Allow
> ```

*(Note ROS 2 Jetson Nano : ROS 2 tourne physiquement sur `team.taild68166.ts.net` (`100.107.26.55`), tandis que le modèle Vision IA tourne sur `spark-20d1` (`100.75.244.79`). PC Imad (`100.74.181.15`) doit donc être partagé/connecté sur le même Tailnet que `team` (`100.107.26.55`).)*

---

## 2. Protocole JSON sur `ws://100.74.181.15:8000/ws/robot`

Tous les messages suivent l'enveloppe `{ "type": "...", "payload": { ... } }`.

### Mustapha → Dashboard (Télémétrie & Vision IA)

| `type` | Rôle | Exemple `payload` | Réponse serveur |
|---|---|---|---|
| `ping` | Heartbeat (toutes les 15 s) | `{}` | `{"type": "pong", "ts": "..."}` |
| `joints` | Angles temps réel ROS 2 (`J1..J6`) | `{"position": [0.5,0,0,0,0,0], "unit": "rad", "gripper": 0.4}` | `{"type": "ack", "event": "joints", "ok": true}` |
| `ai` | Résultats U-Net++ & paires `E/X` | `{"obs_key": "obs-01", "valid": true, "pairs": [...]}` | `{"type": "ack", "event": "ai", "ok": true}` |
| `camera` | Flux image RGB / calibration | `{"source": "rgbd", "rgb_data_url": "data:image/jpeg;base64,..."}` | `{"type": "ack", "event": "camera", "ok": true}` |
| `stitch_done` | Fin d'un point suturé sur le robot réel | `{"stitch_id": 1, "status": "termine", "erreur_cible_mm": 0.32}` | `{"type": "ack", "event": "stitch_done", "ok": true}` |
| `stop_confirmed` | Confirmation freins / arrêt matériel ROS 2 | `{"confirmed": true, "motif": "Arrêt ROS 2 OK"}` | `{"type": "ack", "event": "stop_confirmed", "ok": true}` |
| `incident` | Incident détecté côté robot/capteur | `{"type": "collision", "gravite": "critique", "motif": "contact"}` | `{"type": "ack", "event": "incident", "ok": true}` |

### Dashboard → Mustapha (Ordres en temps réel)

| `type` | Quand il est envoyé | Contenu `payload` |
|---|---|---|
| `welcome` | À la connexion WebSocket | `run_id`, `stitch_id`, `nb_points`, `pairs`, `auth`, `stop` |
| `execute_stitch` | Dès que l'opérateur autorise un point (`M04` → `M05`) | `run_id`, `stitch_id`, `pair` (`E`/`X`), `duration_s` |
| `emergency_stop` | Dès qu'un Arrêt d'urgence (`M07` ou bouton Dashboard) est déclenché | `run_id`, `stitch_id`, `reason`, `ts` |
