# SURGISUTURE AI — Documentation d'Architecture Logicielle ROS 2 (v1.0)

**Auteur :** Mustapha Laaraj — Responsable ROS 2 & Intégration Robotique  
**Plateforme :** NVIDIA Jetson Orin Nano · Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic

## Contenu du Répertoire

- `SURGISUTURE_AI_ROS2_Architecture_v1.0.pdf` — Rapport officiel d'architecture logicielle ROS 2 (PDF vectoriel A4).
- `SURGISUTURE_AI_ROS2_Architecture_v1.0.html` — Source éditable HTML5/CSS Paged Media du rapport.
- `nodes_inventory.csv` — Inventaire complet audité des 22 ensembles de nœuds ROS 2.
- `topics_inventory.csv` — Inventaire complet des 36 groupes de topics, types, fréquences, QoS et statuts.
- `services_inventory.csv` — Inventaire des 20 services ROS 2.
- `actions_inventory.csv` — Inventaire des 3 actions ROS 2 (`FollowJointTrajectory` et `ExecuteSuturingStep`).
- `interfaces_inventory.json` — Définitions IDL verbatim de `surgisuture_interfaces` (5 `.msg`, 2 `.srv`, 1 `.action`).
- `dashboard_data_contract.json` — Contrat JSON WebSocket proposé (20 Hz) pour le Dashboard externe et Digital Twin Web.
- `diagrams/*.svg` — 16 diagrammes vectoriels SVG haute résolution.
- `diagrams/sources/*` — Sources Graphviz `.dot` et sources SVG des diagrammes.
- `scripts/` — Chaîne reproductible de génération :
  - `build_inventories.py`
  - `generate_diagrams.py`
  - `generate_pdf_report.py`

## Prérequis de Régénération

- Graphviz (`dot`, paquet système `graphviz`)
- Python 3.12 + `weasyprint` (`pip3 install --user --break-system-packages weasyprint`)
- `poppler-utils` (`pdftoppm`, `pdfinfo`) pour l'inspection visuelle des pages

## Procédure Complète de Régénération

```bash
cd /home/team/surgisuture_ws/docs/ros2_architecture

# 1. Régénérer les inventaires CSV/JSON et le contrat Dashboard
python3 scripts/build_inventories.py

# 2. Régénérer les 16 diagrammes vectoriels SVG et leurs sources .dot
python3 scripts/generate_diagrams.py

# 3. Régénérer le rapport HTML éditable et compiler le PDF vectoriel A4
python3 scripts/generate_pdf_report.py

# 4. Vérifier le nombre de pages et convertir en PNG pour inspection visuelle
pdfinfo SURGISUTURE_AI_ROS2_Architecture_v1.0.pdf
mkdir -p /tmp/pdf_preview
pdftoppm -png -r 120 SURGISUTURE_AI_ROS2_Architecture_v1.0.pdf /tmp/pdf_preview/page
```

## Notes d'Audit & Typographie

- **Rôle du bras Master physique** : le bras Master passif (6 potentiomètres + ESP32) constitue une **étape intermédiaire de collecte de démonstrations** pour le *Behavior Learning* (ACT / Diffusion Policy) ; dans l'architecture cible finale (Architecture B), il est retiré de la boucle d'exécution au profit de l'inférence autonome supervisée couplée à la Vision AI.
- Les polices demandées (`Montserrat`, `Inter`, `IBM Plex Mono`) n'étant pas installées nativement sur cet hôte Linux ARM64, la substitution documentée utilise `Liberation Sans`, `DejaVu Sans` et `DejaVu Sans Mono`.
- Toutes les entrées des inventaires sont vérifiées directement sur le code source de `/home/team/surgisuture_ws` et l'exécution ROS 2 / Gazebo ; les éléments planifiés sont explicitement étiquetés « Planifié pour intégration future » ou « À définir ».
