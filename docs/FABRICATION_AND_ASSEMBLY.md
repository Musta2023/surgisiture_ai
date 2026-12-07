# SURGISUTURE AI — Instructions de Fabrication 3D et de Montage de la Plateforme

**Avertissement :** Plateforme destinée exclusivement à un démonstrateur de recherche sur support synthétique en silicone sous supervision humaine.

---

## 1. Fichiers CAD prêts à fabriquer (`cad/`)

| Pièce | Fichier STEP (édition CAO) | Fichier STL imprimable (mm) | Dimensions (mm) | Masse estimée (PETG 90%) |
|---|---|---|---|---:|
| **Zone B — Support aiguille (Concept 2)** | `cad/needle_holder.step` | `cad/stl/needle_holder_printable_mm.stl` | `68 × 54 × 111` | `158 g` |
| **Zone D — Station repositionnement 3 baies (Concept 3)** | `cad/needle_reposition_station.step` | `cad/stl/needle_reposition_station_printable_mm.stl` | `132 × 62 × 111` | `569 g` |
| **Embase plateforme 4 zones** | `cad/workstation_baseplate.step` | `cad/stl/workstation_baseplate_mm.stl` | `560 × 510 × 10` | *(usinage MDF / aluminium / acrylique 10 mm)* |
| **Assemblage complet** | `cad/surgisuture_workstation_assembly.step` | — | `560 × 510 × 111` | — |

> **Vérification préalable :** Avant l'impression définitive, mesurer au pied à coulisse l'aiguille réelle (`radius_mm`, `arc_deg`, `wire_diameter_mm`), mettre à jour `cad/params_needle_holder.yaml`, puis relancer `cad/generate_workstation_cad.py`.

---

## 2. Paramètres recommandés d'impression 3D (FDM)
- **Matériau :** PETG (recommandé) ou PLA+ **mat foncé ou bleu/vert contrasté** pour maximiser le contraste de l'aiguille métallique sous la caméra Logitech HD Pro C920.
- **Orientation d'impression :** À plat sur la semelle inférieure (`Z = 0`), **aucun support nécessaire** (encoches en V à 45° auto-portantes, porte-à-faux du capot pointe ≤ 7 mm).
- **Hauteur de couche :** `0.20 mm` (ou `0.16 mm` pour les encoches en V).
- **Périmètres / Remplissage :** `3` périmètres, `35–40 %` gyroid (ou `90 %` si vous souhaitez reproduire exactement la masse simulée).
- **Post-traitement :** Ébavurer légèrement les encoches en V au papier abrasif fin (grain 400) afin que l'aiguille repose librement par gravité sans coincement.

---

## 3. Quincaillerie & Montage mécanique (Repère `base_link` = `(0, 0, 0)`)
1. **Base robot (`0, 0`) :** Fixer l'embase `B_01_Embase_circulaire_D160` sur la plaque de base par `6× vis M4 × 20 mm` + rondelles + écrous freinés (cercle de perçage `Ø144 mm`).
2. **Zone B — Support aiguille (`+310 mm, +165 mm`) :** Fixer par `4× vis M4 × 20 mm` (entraxe `56 × 42 mm`), poche de protection de pointe orientée vers **`+Y`**.
3. **Zone C — Support maquette silicone (`+350 mm, -30 mm`) :** Placer le socle hauteur `70 mm` (`180 × 130 mm`) et poser la maquette silicone `165.56 × 116.75 × 10 mm` avec l'incision linéaire alignée selon l'axe **`+X`**.
4. **Zone D — Station de repositionnement 3 baies (`+280 mm, -195 mm`) :** Fixer par `4× vis M4 × 20 mm` (entraxe `116 × 48 mm`).
5. **Caméra Logitech HD Pro C920 :** Monter en vue plongeante au-dessus de `(330 mm, -15 mm, 520 mm)` couvrant simultanément les Zones B, C et D sans occlusion par le bras en position HOME (Zone A).
