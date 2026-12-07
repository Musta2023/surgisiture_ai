#!/usr/bin/env python3
"""Generate a 3D Volumetric Tetrahedral FEM Mesh of the 165.56 x 116.75 x 10.0 mm incised silicone pad.

Creates a genuine split-node linear incision (80 mm long, 3.5 mm deep) so the left (-Y) and right (+Y)
wound edges are topologically disconnected across the incision plane and deform independently!

Exports:
  - models/silicone_skin/fem/silicone_pad_incised.msh (Gmsh 2.2 ASCII -> SOFA MeshGmshLoader compatible)
  - models/silicone_skin/fem/silicone_pad_incised.vtk (VTK UnstructuredGrid -> ParaView / SOFA MeshVTKLoader)
  - models/silicone_skin/fem/silicone_pad_incised.npz (Fast binary mesh for Jetson real-time FEM node)
"""

import os
import yaml
import numpy as np

SIM_DIR = "/home/team/surgisuture_ws/src/surgisuture_simulation"
CFG_PATH = os.path.join(SIM_DIR, "config", "deformable_silicone_fem.yaml")
OUT_DIR = os.path.join(SIM_DIR, "models", "silicone_skin", "fem")
os.makedirs(OUT_DIR, exist_ok=True)


def generate_incised_tet_mesh(cfg: dict):
    cx, cy = cfg["center_xy_m"]
    L, W, H = cfg["length_x_m"], cfg["width_y_m"], cfg["thickness_z_m"]
    z0 = cfg["bottom_z_m"]
    inc = cfg["incision"]
    nx = int(cfg["mesh_grid"]["nx"])
    ny = int(cfg["mesh_grid"]["ny"])
    nz = int(cfg["mesh_grid"]["nz"])
    assert ny % 2 == 0, "ny must be even so an exact grid plane lies on the incision centerline y = cy!"

    xs = np.linspace(cx - L / 2.0, cx + L / 2.0, nx + 1)
    ys = np.linspace(cy - W / 2.0, cy + W / 2.0, ny + 1)
    # Place exact Z layer at top - incision_depth so the slit depth is exact (3.5 mm)
    z_inc_bottom = z0 + H - inc["depth_m"]
    zs = np.array([z0, z0 + 0.5 * (H - inc["depth_m"]), z_inc_bottom, z0 + H], dtype=float)
    assert len(zs) == nz + 1

    # Base node grid indexing (ix, iy, iz) -> node_id
    nodes = []
    grid_id = np.zeros((nx + 1, ny + 1, nz + 1), dtype=int)
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            for iz, z in enumerate(zs):
                grid_id[ix, iy, iz] = len(nodes)
                nodes.append([x, y, z])

    # Split nodes along the incision plane iy_mid = ny // 2 for x in (x_min, x_max) and iz == nz (top lip!)
    iy_mid = ny // 2
    split_pos_id = {}  # (ix, iz) -> duplicated node index for +Y wound lip
    incision_lip_neg = []
    incision_lip_pos = []
    for ix, x in enumerate(xs):
        if inc["x_min_m"] < x < inc["x_max_m"]:
            # Duplicate top-surface node along incision so -Y and +Y sides open independently
            orig_id = int(grid_id[ix, iy_mid, nz])
            dup_id = len(nodes)
            # Small 0.5 mm physical separation so the slit is geometrically distinct
            nodes[orig_id][1] -= 0.0005
            nodes.append([x, ys[iy_mid] + 0.0005, zs[nz]])
            split_pos_id[(ix, nz)] = dup_id
            incision_lip_neg.append(orig_id)
            incision_lip_pos.append(dup_id)

    nodes = np.array(nodes, dtype=float)

    def node_idx(ix, iy, iz, side_pos: bool) -> int:
        if side_pos and iy == iy_mid and (ix, iz) in split_pos_id:
            return split_pos_id[(ix, iz)]
        return int(grid_id[ix, iy, iz])

    # Subdivide each hexahedron into 5 or 6 Kuhn tetrahedra (positive volume!)
    tets = []
    top_tris = []
    # 6 Kuhn tetrahedra for unit cube vertices:
    # 0:(0,0,0), 1:(1,0,0), 2:(1,1,0), 3:(0,1,0), 4:(0,0,1), 5:(1,0,1), 6:(1,1,1), 7:(0,1,1)
    kuhn = [
        (0, 1, 2, 6),
        (0, 2, 3, 6),
        (0, 3, 7, 6),
        (0, 7, 4, 6),
        (0, 4, 5, 6),
        (0, 5, 1, 6),
    ]

    for ix in range(nx):
        for iy in range(ny):
            side_pos = (iy >= iy_mid)
            for iz in range(nz):
                c = [
                    node_idx(ix,     iy,     iz,     side_pos),
                    node_idx(ix + 1, iy,     iz,     side_pos),
                    node_idx(ix + 1, iy + 1, iz,     side_pos),
                    node_idx(ix,     iy + 1, iz,     side_pos),
                    node_idx(ix,     iy,     iz + 1, side_pos),
                    node_idx(ix + 1, iy,     iz + 1, side_pos),
                    node_idx(ix + 1, iy + 1, iz + 1, side_pos),
                    node_idx(ix,     iy + 1, iz + 1, side_pos),
                ]
                for a, b, d, e in kuhn:
                    tet = [c[a], c[b], c[d], c[e]]
                    # Ensure positive signed volume (det > 0)
                    p0, p1, p2, p3 = nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]
                    vol6 = np.dot(np.cross(p1 - p0, p2 - p0), p3 - p0)
                    if vol6 < 0:
                        tet[1], tet[2] = tet[2], tet[1]
                    tets.append(tet)
                if iz == nz - 1:
                    # Top surface triangles (outward +Z normal)
                    top_tris.append([c[4], c[5], c[6]])
                    top_tris.append([c[4], c[6], c[7]])

    tets = np.array(tets, dtype=int)
    top_tris = np.array(top_tris, dtype=int)

    # Boundary node sets
    fixed_nodes = np.where(np.abs(nodes[:, 2] - z0) < 1e-6)[0]
    top_nodes = np.where(np.abs(nodes[:, 2] - (z0 + H)) < 1e-6)[0]

    # Verify all tetrahedra have strictly positive volume
    v0 = nodes[tets[:, 0]]
    vols = np.einsum("ij,ij->i", np.cross(nodes[tets[:, 1]] - v0, nodes[tets[:, 2]] - v0), nodes[tets[:, 3]] - v0) / 6.0
    assert np.all(vols > 0.0), f"Degenerate tet found! min_vol={vols.min()}"
    total_vol_cm3 = float(vols.sum() * 1e6)
    expected_vol_cm3 = L * W * H * 1e6

    # 1. Export Gmsh 2.2 ASCII (.msh) — directly loadable by SOFA MeshGmshLoader!
    msh_path = os.path.join(OUT_DIR, "silicone_pad_incised.msh")
    with open(msh_path, "w", encoding="utf-8") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n")
        f.write(f"$Nodes\n{len(nodes)}\n")
        for i, (x, y, z) in enumerate(nodes, start=1):
            f.write(f"{i} {x:.6f} {y:.6f} {z:.6f}\n")
        f.write("$EndNodes\n")
        f.write(f"$Elements\n{len(tets)}\n")
        for i, (a, b, c, d) in enumerate(tets, start=1):
            # Element type 4 = 4-node tetrahedron
            f.write(f"{i} 4 2 1 1 {a+1} {b+1} {c+1} {d+1}\n")
        f.write("$EndElements\n")

    # 2. Export Legacy VTK UnstructuredGrid (.vtk) — ParaView & SOFA MeshVTKLoader
    vtk_path = os.path.join(OUT_DIR, "silicone_pad_incised.vtk")
    with open(vtk_path, "w", encoding="utf-8") as f:
        f.write("# vtk DataFile Version 3.0\nSURGISUTURE AI Incised Silicone 3D Tet Mesh\nASCII\nDATASET UNSTRUCTURED_GRID\n")
        f.write(f"POINTS {len(nodes)} double\n")
        for x, y, z in nodes:
            f.write(f"{x:.6f} {y:.6f} {z:.6f}\n")
        f.write(f"CELLS {len(tets)} {len(tets) * 5}\n")
        for a, b, c, d in tets:
            f.write(f"4 {a} {b} {c} {d}\n")
        f.write(f"CELL_TYPES {len(tets)}\n")
        for _ in range(len(tets)):
            f.write("10\n")  # VTK_TETRA = 10

    # 3. Export binary .npz for real-time Jetson FEM solver
    npz_path = os.path.join(OUT_DIR, "silicone_pad_incised.npz")
    np.savez_compressed(
        npz_path,
        nodes=nodes,
        tets=tets,
        top_tris=top_tris,
        fixed_nodes=fixed_nodes,
        top_nodes=top_nodes,
        incision_lip_neg=np.array(incision_lip_neg, dtype=int),
        incision_lip_pos=np.array(incision_lip_pos, dtype=int),
    )

    print(f"Generated 3D Tetrahedral FEM Mesh:")
    print(f"  Nodes: {len(nodes)} (fixed bottom: {len(fixed_nodes)}, top surface: {len(top_nodes)}, split incision pairs: {len(incision_lip_neg)})")
    print(f"  Tetrahedra: {len(tets)} | Min vol: {vols.min()*1e9:.3f} mm^3 | Total vol: {total_vol_cm3:.2f} cm^3 (box: {expected_vol_cm3:.2f} cm^3)")
    print(f"  Exported: {msh_path}, {vtk_path}, {npz_path}")


if __name__ == "__main__":
    cfg = yaml.safe_load(open(CFG_PATH, "r", encoding="utf-8"))["silicone_fem"]
    generate_incised_tet_mesh(cfg)
