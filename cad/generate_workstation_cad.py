#!/usr/bin/env python3
"""Parametric OpenCASCADE B-Rep CAD generator for SURGISUTURE AI Workstation.

Generates:
  - cad/needle_holder.step & cad/stl/needle_holder.stl (Concept 2 — Zone B)
  - cad/needle_reposition_station.step & cad/stl/needle_reposition_station.stl (Concept 3 — Zone D)
  - cad/workstation_baseplate.step & cad/stl/workstation_baseplate.stl
  - cad/surgisuture_workstation_assembly.step (full multi-zone STEP assembly)
  - Gazebo visual & watertight convex-hull collision STLs in src/surgisuture_simulation/models/
  - Isometric view, exploded view, and dimensioned 2D orthographic mechanical drawings in cad/drawings/
"""

import json
import math
import os
import tempfile
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax1, gp_Ax2, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

WS = "/home/team/surgisuture_ws"
CAD_DIR = os.path.join(WS, "cad")
STL_DIR = os.path.join(CAD_DIR, "stl")
DRW_DIR = os.path.join(CAD_DIR, "drawings")
SIM_MODELS = os.path.join(WS, "src", "surgisuture_simulation", "models")

for d in (
    STL_DIR, DRW_DIR,
    os.path.join(SIM_MODELS, "needle_holder", "meshes"),
    os.path.join(SIM_MODELS, "needle_reposition_station", "meshes"),
    os.path.join(SIM_MODELS, "workstation", "meshes"),
):
    os.makedirs(d, exist_ok=True)


def make_box(x0, y0, z0, dx, dy, dz):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape()


def make_cyl_z(cx, cy, z0, r, h):
    ax = gp_Ax2(gp_Pnt(cx, cy, z0), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(ax, r, h).Shape()


def fuse_all(shapes):
    res = shapes[0]
    for s in shapes[1:]:
        res = BRepAlgoAPI_Fuse(res, s).Shape()
    return res


def cut_all(base, tools):
    res = base
    for t in tools:
        res = BRepAlgoAPI_Cut(res, t).Shape()
    return res


def move_shape(shape, dx=0.0, dy=0.0, dz=0.0, rot_z_deg=0.0):
    t_rot = gp_Trsf()
    if abs(rot_z_deg) > 1e-9:
        t_rot.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.radians(rot_z_deg))
    t_tr = gp_Trsf()
    t_tr.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(shape, t_tr.Multiplied(t_rot), True).Shape()


def export_step(shape, path):
    w = STEPControl_Writer()
    w.Transfer(shape, STEPControl_AsIs)
    w.Write(path)


def shape_to_trimesh(shape, scale=1.0, lin_def=0.25, ang_def=0.35):
    BRepMesh_IncrementalMesh(shape, lin_def, False, ang_def, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as tmp:
        p = tmp.name
    try:
        writer.Write(shape, p)
        m = trimesh.load(p, force="mesh")
        if isinstance(m, trimesh.Scene):
            m = trimesh.util.concatenate(list(m.geometry.values()))
        if scale != 1.0:
            m.apply_scale(scale)
        return m
    finally:
        if os.path.exists(p):
            os.remove(p)


def shape_mass_inertia_m(shape_mm, density_kg_m3=1143.0):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape_mm, props)
    vol_mm3 = props.Mass()
    vol_m3 = vol_mm3 * 1e-9
    mass_kg = vol_m3 * density_kg_m3
    com_mm = props.CentreOfMass()
    com_m = [com_mm.X() * 1e-3, com_mm.Y() * 1e-3, com_mm.Z() * 1e-3]
    mat = props.MatrixOfInertia()
    I_mm5 = np.array([
        [mat.Value(1, 1), mat.Value(1, 2), mat.Value(1, 3)],
        [mat.Value(2, 1), mat.Value(2, 2), mat.Value(2, 3)],
        [mat.Value(3, 1), mat.Value(3, 2), mat.Value(3, 3)],
    ])
    I_kgm2 = (mass_kg / vol_mm3) * I_mm5 * 1e-6
    return {
        "mass_kg": round(float(mass_kg), 5),
        "com_m": [round(float(v), 5) for v in com_m],
        "ixx": round(float(I_kgm2[0, 0]), 7),
        "ixy": round(float(I_kgm2[0, 1]), 7),
        "ixz": round(float(I_kgm2[0, 2]), 7),
        "iyy": round(float(I_kgm2[1, 1]), 7),
        "iyz": round(float(I_kgm2[1, 2]), 7),
        "izz": round(float(I_kgm2[2, 2]), 7),
    }


def build_two_point_cradle_head(z_deck=74.0):
    """Build one Concept-2 two-point passive V-rest cradle + recessed tip guard (mm).
    Needle arc lies in Y-Z plane (R=16 mm, center at (0,0,106) -> bottom at (0,0,90) mm):
      - Swage end around y = -15.5, z = 101.9 -> supported at y = -15 mm
      - Sharp tip around y = +15.6, z = 102.5 -> protected inside recessed guard at y = +15..+22 mm
      - Central grasp window: y in [-14, +14] (28 mm wide > 22 mm max open jaw width!)
        and z clearance 16 mm below needle bottom (deck at z=74 mm, needle bottom at z=90 mm)!
    """
    # Left pillar (swage side, y in [-22, -14], x in [-10, +10], z in [74, 105])
    pillar_swage = make_box(-10.0, -22.0, z_deck, 20.0, 8.0, 31.0)
    # Right pillar + protective tip guard hood (tip side, y in [+14, +24], x in [-10, +10], z in [74, 108])
    pillar_tip = make_box(-10.0, 14.0, z_deck, 20.0, 10.0, 34.0)
    # Tip shield cap overhanging slightly over sharp tip (y in [+17, +24], z in [105, 111])
    tip_hood = make_box(-10.0, 17.0, z_deck + 31.0, 20.0, 7.0, 6.0)
    head = fuse_all([pillar_swage, pillar_tip, tip_hood])

    # Cut V-notches (rotated 45 deg boxes along Y) centered at x=0 for passive self-centering at z=99..102
    v_cut_raw = make_box(-2.2, -30.0, -2.2, 4.4, 60.0, 4.4)
    tr_v = gp_Trsf()
    tr_v.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), math.radians(45.0))
    v_rot = BRepBuilderAPI_Transform(v_cut_raw, tr_v, True).Shape()
    notch_swage = move_shape(v_rot, 0.0, 0.0, z_deck + 27.5)
    # Recessed pocket for the sharp tip inside pillar_tip (x in [-3.5, +3.5], y in [+14, +20.5], z in [99, 106])
    tip_pocket = make_box(-3.5, 13.5, z_deck + 25.0, 7.0, 7.0, 7.0)
    head = cut_all(head, [notch_swage, tip_pocket])
    return head


# ---------------------------------------------------------------------------
# 1. Build Concept 2 — Zone B Needle Storage Holder
# ---------------------------------------------------------------------------
print("Building Concept 2: Needle Holder (Zone B)...")
base_b = make_box(-34.0, -27.0, 0.0, 68.0, 54.0, 8.0)
pedestal_b = make_box(-16.0, -24.0, 8.0, 32.0, 48.0, 66.0)
cradle_b = build_two_point_cradle_head(z_deck=74.0)
holder_solid = fuse_all([base_b, pedestal_b, cradle_b])

# 4x M4 mounting holes (56 x 42 mm pattern)
holes_b = [
    make_cyl_z(sx * 28.0, sy * 21.0, -1.0, 2.2, 12.0)
    for sx in (-1, 1) for sy in (-1, 1)
]
# Central contrast inspection well cut in pedestal top (for overhead camera contrast & jaw clearance)
well_b = make_box(-12.0, -14.0, 68.0, 24.0, 28.0, 8.0)
holder_solid = cut_all(holder_solid, holes_b + [well_b])

export_step(holder_solid, os.path.join(CAD_DIR, "needle_holder.step"))
m_holder_mm = shape_to_trimesh(holder_solid, scale=1.0)
m_holder_mm.export(os.path.join(STL_DIR, "needle_holder_printable_mm.stl"))

m_holder_m = m_holder_mm.copy(); m_holder_m.apply_scale(0.001)
m_holder_m.export(os.path.join(SIM_MODELS, "needle_holder", "meshes", "needle_holder_visual.stl"))
m_holder_col = trimesh.convex.convex_hull(m_holder_m.vertices, qhull_options="QJ Pp")
m_holder_col.export(os.path.join(SIM_MODELS, "needle_holder", "meshes", "needle_holder_collision.stl"))
holder_props = shape_mass_inertia_m(holder_solid)
print("  Needle Holder props:", holder_props, "| faces:", len(m_holder_m.faces))

# ---------------------------------------------------------------------------
# 2. Build Concept 3 — Zone D Multi-Slot Needle Repositioning Station (3 bays)
# ---------------------------------------------------------------------------
print("Building Concept 3: Multi-Slot Needle Repositioning Station (Zone D)...")
base_d = make_box(-66.0, -31.0, 0.0, 132.0, 62.0, 8.0)
pedestal_d = make_box(-58.0, -26.0, 8.0, 116.0, 52.0, 66.0)
bay_x_offsets = [-38.0, 0.0, +38.0]
bay_angles = [-20.0, 0.0, +20.0]
bays = [
    move_shape(build_two_point_cradle_head(z_deck=74.0), dx=bx, dy=0.0, dz=0.0, rot_z_deg=ang)
    for bx, ang in zip(bay_x_offsets, bay_angles)
]
reposition_solid = fuse_all([base_d, pedestal_d] + bays)

holes_d = [
    make_cyl_z(sx * 58.0, sy * 24.0, -1.0, 2.2, 12.0)
    for sx in (-1, 1) for sy in (-1, 1)
]
reposition_solid = cut_all(reposition_solid, holes_d)

export_step(reposition_solid, os.path.join(CAD_DIR, "needle_reposition_station.step"))
m_repo_mm = shape_to_trimesh(reposition_solid, scale=1.0)
m_repo_mm.export(os.path.join(STL_DIR, "needle_reposition_station_printable_mm.stl"))

m_repo_m = m_repo_mm.copy(); m_repo_m.apply_scale(0.001)
m_repo_m.export(os.path.join(SIM_MODELS, "needle_reposition_station", "meshes", "needle_reposition_visual.stl"))
m_repo_col = trimesh.convex.convex_hull(m_repo_m.vertices, qhull_options="QJ Pp")
m_repo_col.export(os.path.join(SIM_MODELS, "needle_reposition_station", "meshes", "needle_reposition_collision.stl"))
repo_props = shape_mass_inertia_m(reposition_solid)
print("  Reposition Station props:", repo_props, "| faces:", len(m_repo_m.faces))

# ---------------------------------------------------------------------------
# 3. Build Workstation Baseplate (Zones A/B/C/D mounting breadboard)
# ---------------------------------------------------------------------------
print("Building Workstation Baseplate...")
# Spans x in [-100, +460] (560 mm), y in [-270, +240] (510 mm), z in [-10, 0] (top surface at z=0)
plate = make_box(-100.0, -270.0, -10.0, 560.0, 510.0, 10.0)
# Subtle bolt grid holes for Robot base (0,0), Zone B (310, 165), Zone D (280, -195)
plate_holes = []
for a in range(0, 360, 60):
    rad = math.radians(a)
    plate_holes.append(make_cyl_z(72.0 * math.cos(rad), 72.0 * math.sin(rad), -11.0, 2.2, 12.0))
for sx in (-1, 1):
    for sy in (-1, 1):
        plate_holes.append(make_cyl_z(310.0 + sx * 28.0, 165.0 + sy * 21.0, -11.0, 2.2, 12.0))
        plate_holes.append(make_cyl_z(280.0 + sx * 58.0, -195.0 + sy * 24.0, -11.0, 2.2, 12.0))
plate_solid = cut_all(plate, plate_holes)

export_step(plate_solid, os.path.join(CAD_DIR, "workstation_baseplate.step"))
m_plate_mm = shape_to_trimesh(plate_solid, scale=1.0, lin_def=0.8)
m_plate_mm.export(os.path.join(STL_DIR, "workstation_baseplate_mm.stl"))
m_plate_m = m_plate_mm.copy(); m_plate_m.apply_scale(0.001)
m_plate_m.export(os.path.join(SIM_MODELS, "workstation", "meshes", "workstation_baseplate.stl"))

# ---------------------------------------------------------------------------
# 4. Full Workstation STEP Assembly (Baseplate + Zone B + Zone C + Zone D)
# ---------------------------------------------------------------------------
print("Building full STEP Assembly...")
sil_fixture = make_box(350.0 - 90.0, -30.0 - 65.0, 0.0, 180.0, 130.0, 70.0)
sil_pad = make_box(350.0 - 82.78, -30.0 - 58.375, 70.0, 165.56, 116.75, 10.0)
sil_groove = make_box(350.0 - 40.0, -30.0 - 1.5, 76.5, 80.0, 3.0, 4.0)
sil_pad_cut = BRepAlgoAPI_Cut(sil_pad, sil_groove).Shape()

builder = BRep_Builder()
asm = TopoDS_Compound()
builder.MakeCompound(asm)
builder.Add(asm, plate_solid)
builder.Add(asm, move_shape(holder_solid, 310.0, 165.0, 0.0))
builder.Add(asm, sil_fixture)
builder.Add(asm, sil_pad_cut)
builder.Add(asm, move_shape(reposition_solid, 280.0, -195.0, 0.0))
export_step(asm, os.path.join(CAD_DIR, "surgisuture_workstation_assembly.step"))

# Save computed properties
meta_cad = {
    "needle_holder": holder_props,
    "needle_reposition_station": repo_props,
    "zones_m": {
        "zone_a_home": [0.340, -0.030, 0.160],
        "zone_b_holder": [0.310, 0.165, 0.000],
        "zone_b_needle_center": [0.310, 0.165, 0.106],
        "zone_b_needle_grasp": [0.310, 0.165, 0.090],
        "zone_c_silicone": [0.350, -0.030, 0.000],
        "zone_d_reposition": [0.280, -0.195, 0.000],
        "zone_d_slot_centers": [
            [0.242, -0.195, 0.090],
            [0.280, -0.195, 0.090],
            [0.318, -0.195, 0.090],
        ],
    },
}
with open(os.path.join(CAD_DIR, "cad_properties.json"), "w") as f:
    json.dump(meta_cad, f, indent=2)

# ---------------------------------------------------------------------------
# 5. Generate Isometric & Exploded Views + Dimensioned Mechanical Drawings
# ---------------------------------------------------------------------------
print("Rendering Isometric, Exploded, and Dimensioned Technical Drawings...")


def plot_mesh_3d(ax, mesh, color, offset=(0, 0, 0), alpha=0.95):
    v = mesh.vertices + np.array(offset)
    faces = mesh.faces
    step = max(1, len(faces) // 1200)
    poly = Poly3DCollection(v[faces[::step]], facecolor=color, edgecolor=(0.1, 0.1, 0.1, 0.15), linewidths=0.2, alpha=alpha)
    ax.add_collection3d(poly)


# Load needle & silicone meshes (in mm) for assembly renders
m_ndl = trimesh.load(os.path.join(SIM_MODELS, "surgical_needle", "meshes", "surgical_needle_visual.stl"), force="mesh")
m_ndl.apply_scale(1000.0)
m_sil = trimesh.load(os.path.join(SIM_MODELS, "silicone_skin", "meshes", "silicone_pad_incised.stl"), force="mesh")
m_sil.apply_scale(1000.0)
m_fix = trimesh.creation.box(extents=[180.0, 130.0, 70.0])
m_fix.apply_translation([0.0, 0.0, 35.0])

fig = plt.figure(figsize=(15, 6.5), facecolor="#181c22")
# Left: Assembled Isometric Workstation View
ax1 = fig.add_subplot(1, 2, 1, projection="3d", facecolor="#181c22")
plot_mesh_3d(ax1, m_plate_mm, "#2e3540", (0, 0, 0))
plot_mesh_3d(ax1, m_holder_mm, "#3b82f6", (310, 165, 0))
plot_mesh_3d(ax1, m_ndl, "#e2e8f0", (310, 165, 106))
plot_mesh_3d(ax1, m_fix, "#475569", (350, -30, 0))
plot_mesh_3d(ax1, m_sil, "#e09f89", (350, -30, 70))
plot_mesh_3d(ax1, m_repo_mm, "#10b981", (280, -195, 0))
ax1.text(0, 0, 15, "Robot Base\n(0,0)", color="#facc15", fontsize=9, ha="center")
ax1.text(310, 165, 125, "Zone B\nNeedle Holder", color="#93c5fd", fontsize=9, ha="center")
ax1.text(350, -30, 100, "Zone C\nSilicone Pad", color="#fca5a5", fontsize=9, ha="center")
ax1.text(280, -195, 125, "Zone D\nReposition Station", color="#6ee7b7", fontsize=9, ha="center")
ax1.set_xlim(-110, 470); ax1.set_ylim(-280, 250); ax1.set_zlim(-15, 180)
ax1.set_box_aspect([580, 530, 195])
ax1.view_init(elev=28, azim=-130)
ax1.set_title("SURGISUTURE AI — Vue Isométrique Assemblée (mm)", color="white", fontsize=12)
ax1.tick_params(colors="white", labelsize=8)

# Right: Exploded View of Zone B Holder + Needle + Baseplate
ax2 = fig.add_subplot(1, 2, 2, projection="3d", facecolor="#181c22")
plot_mesh_3d(ax2, m_plate_mm, "#2e3540", (0, 0, -40), alpha=0.65)
plot_mesh_3d(ax2, m_holder_mm, "#3b82f6", (310, 165, 15))
plot_mesh_3d(ax2, m_ndl, "#f8fafc", (310, 165, 160))
plot_mesh_3d(ax2, m_fix, "#475569", (350, -30, 10))
plot_mesh_3d(ax2, m_sil, "#e09f89", (350, -30, 110))
plot_mesh_3d(ax2, m_repo_mm, "#10b981", (280, -195, 15))
# Exploded alignment dashed lines
for x, y, z0, z1 in [(310, 165, -35, 155), (350, -30, -35, 115), (280, -195, -35, 85)]:
    ax2.plot([x, x], [y, y], [z0, z1], "--", color="#94a3b8", linewidth=1.0)
ax2.set_xlim(-110, 470); ax2.set_ylim(-280, 250); ax2.set_zlim(-55, 190)
ax2.set_box_aspect([580, 530, 245])
ax2.view_init(elev=24, azim=-135)
ax2.set_title("SURGISUTURE AI — Vue Éclatée de la Plateforme (mm)", color="white", fontsize=12)
ax2.tick_params(colors="white", labelsize=8)

plt.tight_layout()
plt.savefig(os.path.join(DRW_DIR, "workstation_isometric_and_exploded.png"), dpi=150, facecolor="#181c22")
plt.close(fig)

# Dimensioned 2D Orthographic Mechanical Drawing of Concept 2 Needle Holder (mm)
fig2, axes = plt.subplots(1, 3, figsize=(16, 5.5), facecolor="white")


def draw_dim(ax, p1, p2, text, offset=(0, 6), color="#1d4ed8"):
    ax.annotate("", xy=p1, xytext=p2, arrowprops=dict(arrowstyle="<->", color=color, lw=1.1))
    mx, my = (p1[0] + p2[0]) / 2 + offset[0], (p1[1] + p2[1]) / 2 + offset[1]
    ax.text(mx, my, text, color=color, fontsize=8.5, ha="center", va="center", weight="bold",
            bbox=dict(boxstyle="round,pad=0.15", facecolor="white", edgecolor="none", alpha=0.85))


# Front View (Y-Z plane showing 28 mm central gripper cutout + V-notches + tip guard + needle)
ax = axes[0]
ax.set_title("Vue de Face (Plan Y-Z) — Dégagement Gripper", fontsize=10, weight="bold")
ax.add_patch(Rectangle((-27, 0), 54, 8, fill=True, facecolor="#dbeafe", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Rectangle((-24, 8), 48, 66, fill=True, facecolor="#eff6ff", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Rectangle((-22, 74), 8, 31, fill=True, facecolor="#bfdbfe", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Rectangle((14, 74), 10, 34, fill=True, facecolor="#bfdbfe", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Rectangle((17, 105), 7, 6, fill=True, facecolor="#93c5fd", edgecolor="#0f172a", lw=1.4))
# Draw curved needle arc in red
phis = np.linspace(math.radians(-75), math.radians(75), 60)
ax.plot(16.0 * np.sin(phis), 106.0 - 16.0 * np.cos(phis), color="#dc2626", lw=2.5, label="Aiguille R=16 mm")
ax.add_patch(Rectangle((-11, 86), 22, 8, fill=False, edgecolor="#16a34a", ls="--", lw=1.3, label="Mors ouverts (22×8 mm)"))
draw_dim(ax, (-14, 80), (14, 80), "28.0 mm", offset=(0, -5))
draw_dim(ax, (-27, -7), (27, -7), "54.0 mm", offset=(0, -5))
draw_dim(ax, (-32, 0), (-32, 74), "74.0 mm", offset=(-9, 0))
draw_dim(ax, (31, 0), (31, 111), "111.0 mm", offset=(10, 0))
ax.set_xlim(-46, 46); ax.set_ylim(-18, 125); ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
ax.legend(loc="lower center", fontsize=7.5)
ax.set_xlabel("Y (mm)"); ax.set_ylabel("Z (mm)")

# Top View (X-Y plane showing 68 x 54 mm base + 4x M4 holes 56 x 42 mm)
ax = axes[1]
ax.set_title("Vue de Dessus (Plan X-Y) — Embase 4×M4", fontsize=10, weight="bold")
ax.add_patch(Rectangle((-34, -27), 68, 54, fill=True, facecolor="#dbeafe", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Rectangle((-16, -24), 32, 48, fill=True, facecolor="#eff6ff", edgecolor="#0f172a", lw=1.2))
ax.add_patch(Rectangle((-10, -22), 20, 8, fill=True, facecolor="#bfdbfe", edgecolor="#0f172a", lw=1.2))
ax.add_patch(Rectangle((-10, 14), 20, 10, fill=True, facecolor="#bfdbfe", edgecolor="#0f172a", lw=1.2))
for sx in (-1, 1):
    for sy in (-1, 1):
        ax.add_patch(Circle((sx * 28, sy * 21), 2.2, facecolor="white", edgecolor="#0f172a", lw=1.3))
ax.plot([0, 0], [-15.5, 15.6], color="#dc2626", lw=2.5)
draw_dim(ax, (-34, -34), (34, -34), "68.0 mm", offset=(0, -5))
draw_dim(ax, (-28, 33), (28, 33), "56.0 mm (entraxe M4)", offset=(0, 5))
draw_dim(ax, (41, -21), (41, 21), "42.0 mm", offset=(10, 0))
ax.text(-28, -21, "4×Ø4.4", color="#0f172a", fontsize=7.5, ha="right", va="top")
ax.set_xlim(-48, 56); ax.set_ylim(-44, 44); ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)")

# Platform Top Layout (Zones A, B, C, D in robot base_link frame)
ax = axes[2]
ax.set_title("Implantation Plateforme — Zones A/B/C/D (mm)", fontsize=10, weight="bold")
ax.add_patch(Rectangle((-100, -270), 560, 510, fill=True, facecolor="#f1f5f9", edgecolor="#0f172a", lw=1.4))
ax.add_patch(Circle((0, 0), 80, facecolor="#334155", edgecolor="#0f172a", lw=1.4))
ax.text(0, 0, "Base Robot\n(0, 0)", color="white", fontsize=8, ha="center", va="center", weight="bold")
# Zone B
ax.add_patch(Rectangle((310 - 34, 165 - 27), 68, 54, facecolor="#93c5fd", edgecolor="#1d4ed8", lw=1.4))
ax.text(310, 165, "Zone B\nHolder\n(310, +165)", fontsize=7.5, ha="center", va="center", weight="bold")
# Zone C
ax.add_patch(Rectangle((350 - 82.78, -30 - 58.375), 165.56, 116.75, facecolor="#fecaca", edgecolor="#b91c1c", lw=1.4))
ax.plot([310, 390], [-30, -30], color="#991b1b", lw=2.5)
ax.text(350, -30 - 30, "Zone C — Silicone\n165.56×116.75 mm\n(350, -30)", fontsize=7.5, ha="center", va="center", weight="bold")
# Zone D
ax.add_patch(Rectangle((280 - 66, -195 - 31), 132, 62, facecolor="#a7f3d0", edgecolor="#047857", lw=1.4))
ax.text(280, -195, "Zone D — Station 3 Baies\n(280, -195)", fontsize=7.5, ha="center", va="center", weight="bold")
# Zone A marker
ax.plot(340, -30, "k*", markersize=10)
ax.text(230, -30, "Zone A (HOME)\nz=160 mm", fontsize=7.5, ha="center", color="#0f172a",
        bbox=dict(boxstyle="round,pad=0.2", facecolor="#fef08a", edgecolor="#ca8a04"))
ax.set_xlim(-120, 480); ax.set_ylim(-290, 260); ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
ax.set_xlabel("X base_link (mm)"); ax.set_ylabel("Y base_link (mm)")

fig2.suptitle("SURGISUTURE AI — Plan Mécanique Coté : Support Aiguille (Concept 2) & Plateforme 4 Zones", fontsize=12, weight="bold")
plt.tight_layout()
plt.savefig(os.path.join(DRW_DIR, "needle_holder_and_workstation_drawing.png"), dpi=160, facecolor="white")
plt.close(fig2)

print("CAD STEP, STL, and technical drawings generated successfully!")
