"""Edge-triggered, deduplicated ROS 2 fault-to-incident detector.

Maps ONLY actual verified ROS 2 hardware faults, safety events, watchdog timeouts,
emergency stops, saturation events, and verified collision alarms into Dashboard
`IncidentIngestPayload` records for POST /api/ingest/incident.

Strict honesty & anti-spam invariants:
  - NEVER fabricates force-sensor or J4 collision incidents.
  - Only reports `type="collision"` when `/suturing/collision_alarm` explicitly fires.
  - Deduplicates identical active faults and applies a cooldown window so 50 Hz
    control loops NEVER spam the Dashboard with duplicate incidents.
"""

from __future__ import annotations

import threading
import time
from typing import Dict, Iterable, List, Optional, Set, Tuple

from surgisuture_dashboard_bridge.schemas import IncidentIngestPayload

# Maps actual ESP32 / SafetyManager fault codes -> (incident_type, gravite, motif, action_conseillee)
# Strictly complies with live Dashboard OpenAPI v0.2.0 IncidentPayload enums:
#   type    in {perception, cible, refus_operateur, delai_depasse, annulation,
#               collision, arret_non_confirme, erreur, echec, statut_inconnu}
#   gravite in {avertissement, critique}
FAULT_INCIDENT_CATALOG: Dict[str, Tuple[str, str, str, str]] = {
    'TRACKING_ERR': (
        'erreur',
        'critique',
        '[TRACKING_ERR] Erreur de suivi servomoteur dépassant le seuil de sécurité',
        'Maintenir le robot désarmé et inspecter le jeu mécanique ou blocage',
    ),
    'ADC_J1': (
        'erreur',
        'critique',
        '[ADC_J1] Retour analogique MG996R invalide ou hors plage sur J1 (GPIO26)',
        'Vérifier le câblage ADC2 J1 et réexécuter la lecture de pose passive',
    ),
    'ADC_J2': (
        'erreur',
        'critique',
        '[ADC_J2] Retour analogique MG996R invalide ou hors plage sur J2 (GPIO25)',
        'Soutenir le bras (J2 chargé par gravité) et vérifier le câblage ADC2 J2',
    ),
    'ADC_J3': (
        'erreur',
        'critique',
        '[ADC_J3] Retour analogique MG996R invalide ou hors plage sur J3 (GPIO33)',
        'Soutenir le bras et vérifier le câblage ADC1 J3',
    ),
    'SLAVE_FEEDBACK_INVALID': (
        'erreur',
        'critique',
        '[SLAVE_FEEDBACK_INVALID] Flux de retour analogique Esclave invalide',
        'Ne pas armer le robot; inspecter les mesures potentiomètres internes',
    ),
    'POSE_UNSTABLE': (
        'erreur',
        'avertissement',
        '[POSE_UNSTABLE] Instabilité détectée lors de la capture passive de la pose initiale',
        'Stabiliser le robot mécaniquement et relancer Stage 3 (read_current_pose)',
    ),
    'WATCHDOG': (
        'delai_depasse',
        'critique',
        '[WATCHDOG] Expiration du watchdog de communication sur ESP32 Esclave',
        'Vérifier la liaison série USB et la fréquence des commandes Jetson',
    ),
    'JETSON_SLAVE_FB_TIMEOUT': (
        'delai_depasse',
        'critique',
        '[JETSON_SLAVE_FB_TIMEOUT] Perte de télémétrie ESP32 Esclave détectée par le superviseur sécurité',
        'Vérifier le câble USB ESP32 Esclave et le statut matériel avant réarmement',
    ),
    'JETSON_MASTER_TIMEOUT': (
        'delai_depasse',
        'avertissement',
        '[JETSON_MASTER_TIMEOUT] Perte de télémétrie ESP32 Maître pendant la téléopération',
        'Téléopération suspendue; vérifier la connexion USB ESP32 Maître',
    ),
    'SLAVE_DISCONNECTED': (
        'delai_depasse',
        'critique',
        '[SLAVE_DISCONNECTED] ESP32 Esclave déconnecté du port série Jetson',
        'Reconnecter ESP32 Esclave et exécuter la vérification matérielle',
    ),
    'PCA_MISSING': (
        'erreur',
        'critique',
        '[PCA_MISSING] Contrôleur PWM PCA9685 (I2C 0x40) introuvable sur ESP32 Esclave',
        'Vérifier le bus I2C (SDA=GPIO21, SCL=GPIO22) et alimentation 5V logique',
    ),
    'PCA9685_UNAVAILABLE': (
        'erreur',
        'critique',
        '[PCA9685_UNAVAILABLE] Contrôleur PCA9685 indisponible lors du contrôle matériel',
        'Vérifier le bus I2C PCA9685 avant toute autorisation de mouvement',
    ),
    'VEL_RUNAWAY': (
        'erreur',
        'critique',
        '[VEL_RUNAWAY] Vitesse mesurée excessive (emballement servomoteur détecté)',
        'Arrêt immédiat et inspection matérielle avant tout réarmement',
    ),
    'BUMPLESS_JUMP': (
        'erreur',
        'critique',
        "[BUMPLESS_JUMP] Saut angulaire anormal détecté lors de l'activation bumpless",
        'Recalibrer le zéro/tension du servomoteur concerné avant réarmement',
    ),
    'ESTOP': (
        'erreur',
        'critique',
        "[ESTOP] Arrêt d'urgence verrouillé sur le contrôleur Esclave",
        "Inspecter la scène et réarmer manuellement après levée de l'E-Stop",
    ),
    'SW_ESTOP': (
        'erreur',
        'critique',
        "[SW_ESTOP] Arrêt d'urgence logiciel engagé",
        'Contrôler le robot puis libérer explicitement le verrou logiciel',
    ),
    'ESTOP_ACTIVE': (
        'erreur',
        'critique',
        "[ESTOP_ACTIVE] Arrêt d'urgence matériel ou logiciel actif",
        "Vérifier le bouton d'arrêt d'urgence matériel et la sécurité de la scène",
    ),
    'LIMIT_VIOLATION': (
        'erreur',
        'avertissement',
        '[LIMIT_VIOLATION] Violation de limite mécanique ou enveloppe de commissioning détectée',
        'Ramener le bras Maître dans la zone autorisée',
    ),
    'SERIAL_CRC': (
        'erreur',
        'avertissement',
        '[SERIAL_CRC] Erreurs CRC16 détectées sur la liaison série ESP32',
        'Vérifier le blindage et la qualité du câble USB série',
    ),
}


def _normalize_fault_code(code: str) -> str:
    clean = code.strip().upper()
    if clean.startswith('SLAVE_') and clean[6:] in FAULT_INCIDENT_CATALOG:
        return clean[6:]
    return clean


class IncidentDetector:
    """Tracks active ROS 2 fault keys and emits deduplicated IncidentIngestPayload objects."""

    def __init__(
        self,
        cooldown_s: float = 15.0,
        report_saturation: bool = False,
    ) -> None:
        self._lock = threading.Lock()
        self._cooldown_s = max(1.0, float(cooldown_s))
        self._report_saturation = bool(report_saturation)

        self._active_fault_keys: Set[str] = set()
        self._last_emitted_mono: Dict[str, float] = {}
        self._prev_collision_alarm: bool = False
        self._prev_hw_watchdog: Dict[str, bool] = {}

    def _should_emit(self, key: str, now_mono: float) -> bool:
        last = self._last_emitted_mono.get(key)
        if last is not None and (now_mono - last) < self._cooldown_s:
            return False
        self._last_emitted_mono[key] = now_mono
        return True

    def evaluate_safety_faults(
        self,
        active_faults: Iterable[str],
        software_estop: bool = False,
        hardware_estop: bool = False,
        stitch_id: Optional[int] = None,
        now_mono: Optional[float] = None,
    ) -> List[IncidentIngestPayload]:
        """Compare current active fault set against previously seen faults and emit new incidents."""
        now = time.monotonic() if now_mono is None else float(now_mono)
        current_keys: Set[str] = set()
        for raw_code in active_faults:
            if raw_code and str(raw_code).strip():
                current_keys.add(_normalize_fault_code(str(raw_code)))
        if hardware_estop:
            current_keys.add('ESTOP_ACTIVE')
        elif software_estop:
            current_keys.add('SW_ESTOP')

        emitted: List[IncidentIngestPayload] = []
        with self._lock:
            newly_raised = sorted(current_keys - self._active_fault_keys)
            self._active_fault_keys = set(current_keys)

            for key in newly_raised:
                if not self._should_emit(f'fault:{key}', now):
                    continue
                if key in FAULT_INCIDENT_CATALOG:
                    inc_type, gravite, motif, action = FAULT_INCIDENT_CATALOG[key]
                else:
                    inc_type = 'erreur'
                    gravite = 'critique'
                    motif = f'[{key}] Défaut contrôleur détecté: {key}'
                    action = 'Inspecter les journaux ROS 2 et vérifier le statut sécurité'
                emitted.append(
                    IncidentIngestPayload(
                        type=inc_type,
                        gravite=gravite,
                        motif=motif,
                        action_conseillee=action,
                        stitch_id=stitch_id,
                    )
                )
        return emitted

    def evaluate_hardware_status(
        self,
        device_role: str,
        watchdog_triggered: bool,
        status_message: str,
        stitch_id: Optional[int] = None,
        now_mono: Optional[float] = None,
    ) -> Optional[IncidentIngestPayload]:
        """Emit an incident on rising edge of HardwareStatus.watchdog_triggered."""
        now = time.monotonic() if now_mono is None else float(now_mono)
        role = device_role.strip().lower()
        with self._lock:
            prev = self._prev_hw_watchdog.get(role, False)
            self._prev_hw_watchdog[role] = bool(watchdog_triggered)
            if not watchdog_triggered or prev:
                return None
            if not self._should_emit(f'hw_wd:{role}', now):
                return None
        return IncidentIngestPayload(
            type='delai_depasse',
            gravite='critique' if role == 'slave' else 'avertissement',
            motif=f'[HW_WATCHDOG_{role.upper()}] Watchdog matériel {role.upper()}: {status_message or "timeout communication"}',
            action_conseillee=f'Vérifier la liaison série ESP32 {role.upper()} et son alimentation',
            stitch_id=stitch_id,
        )

    def evaluate_collision_alarm(
        self,
        alarm_active: bool,
        source_detail: str = 'Alarme collision ROS 2 (/suturing/collision_alarm)',
        stitch_id: Optional[int] = None,
        now_mono: Optional[float] = None,
    ) -> Optional[IncidentIngestPayload]:
        """Emit a collision incident ONLY when a verified collision alarm transitions False -> True."""
        now = time.monotonic() if now_mono is None else float(now_mono)
        with self._lock:
            prev = self._prev_collision_alarm
            self._prev_collision_alarm = bool(alarm_active)
            if not alarm_active or prev:
                return None
            if not self._should_emit('collision_alarm', now):
                return None
        return IncidentIngestPayload(
            type='collision',
            gravite='critique',
            motif=source_detail,
            action_conseillee='Arrêt immédiat et contrôle de la scène',
            stitch_id=stitch_id,
        )

    def evaluate_saturation(
        self,
        clamped: List[bool],
        saturation_reasons: List[str],
        stitch_id: Optional[int] = None,
        now_mono: Optional[float] = None,
    ) -> Optional[IncidentIngestPayload]:
        """Optionally report mechanical limit saturation transitions (disabled by default during commissioning)."""
        if not self._report_saturation or not any(clamped):
            return None
        now = time.monotonic() if now_mono is None else float(now_mono)
        active = [
            f'J{i + 1}:{reason}'
            for i, (is_c, reason) in enumerate(zip(clamped, saturation_reasons))
            if is_c and reason and reason != 'NONE'
        ]
        if not active:
            return None
        sig = ','.join(active)
        with self._lock:
            if not self._should_emit(f'sat:{sig}', now):
                return None
        return IncidentIngestPayload(
            type='erreur',
            gravite='avertissement',
            motif=f'[SATURATION] Saturation mécanique/enveloppe active ({sig})',
            action_conseillee='Réduire le déplacement Maître pour revenir dans la plage utile',
            stitch_id=stitch_id,
        )
