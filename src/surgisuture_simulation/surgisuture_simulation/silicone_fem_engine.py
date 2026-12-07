"""Real-Time 3D Volumetric Tetrahedral FEM Engine & Needle-Silicone Interaction Model.

Implements:
  - True 3D P1 tetrahedral finite-element stiffness assembly K = sum(V_e * B_e^T * D * B_e)
  - Exact Dirichlet boundary condition on bonded bottom face (u = 0 at z = 0.070 m)
  - Split-node linear incision (wound lips deform independently)
  - 3-regime physical needle-silicone interaction:
      1. FREE_SPACE
      2. SURFACE_INDENTATION (FEM-computed elastic compliance until |F_n| >= F_puncture)
      3. PENETRATION_AND_TRAVERSAL (post-puncture force drop, axial cutting + sliding friction,
         lateral tissue deformation, incision lip opening, and exit tenting breakthrough)
"""

from dataclasses import dataclass
import time
from typing import Dict, Optional, Tuple
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu


@dataclass
class FEMStepResult:
    regime: str                  # FREE_SPACE | SURFACE_INDENTATION | PENETRATION_AND_TRAVERSAL | EXIT_BREAKTHROUGH
    punctured: bool
    in_contact: bool
    indentation_depth_mm: float
    penetration_depth_mm: float
    reaction_force_n: np.ndarray     # [Fx, Fy, Fz] exerted BY silicone ON needle (N)
    reaction_torque_nm: np.ndarray   # [Tx, Ty, Tz] about needle tip (N*m)
    max_deformation_mm: float
    incision_opening_mm: float
    solver_time_ms: float
    deformed_nodes: np.ndarray       # (N, 3) world coordinates (m)
    nodal_disp_mag: np.ndarray       # (N,) displacement magnitude (m)


class SiliconeFEMEngine:
    """Real-time 3D linear elastic tetrahedral FEM solver for the incised silicone pad."""

    def __init__(self, mesh_npz_path: str, cfg: dict) -> None:
        data = np.load(mesh_npz_path)
        self.nodes_rest: np.ndarray = data['nodes'].astype(np.float64)
        self.tets: np.ndarray = data['tets'].astype(np.int32)
        self.top_tris: np.ndarray = data['top_tris'].astype(np.int32)
        self.fixed_nodes: np.ndarray = data['fixed_nodes'].astype(np.int32)
        self.top_nodes: np.ndarray = data['top_nodes'].astype(np.int32)
        self.lip_neg: np.ndarray = data['incision_lip_neg'].astype(np.int32)
        self.lip_pos: np.ndarray = data['incision_lip_pos'].astype(np.int32)

        self.cfg = cfg
        mat = cfg['material']
        inter = cfg['needle_interaction']
        self.E = float(mat['youngs_modulus_pa'])
        self.nu = float(mat['poissons_ratio'])
        self.cx, self.cy = float(cfg['center_xy_m'][0]), float(cfg['center_xy_m'][1])
        self.hx = float(cfg['length_x_m']) / 2.0
        self.hy = float(cfg['width_y_m']) / 2.0
        self.z_bot = float(cfg['bottom_z_m'])
        self.z_top = float(cfg['top_surface_z_m'])
        self.inc_y = float(cfg['incision']['y_center_m'])

        self.r_contact = float(inter['contact_patch_radius_m'])
        self.f_puncture = float(inter['puncture_force_threshold_n'])
        self.f_cut = float(inter['cutting_force_n'])
        self.mu_slide = float(inter['sliding_friction_mu'])
        self.k_lat = float(inter['lateral_stiffness_n_m'])
        self.f_exit_tent = float(inter['exit_tenting_force_n'])
        self.max_disp = float(inter['max_nodal_displacement_m'])

        # Configurable emergence & regrasp parameters (deformable-surface aware)
        em = cfg.get('needle_emergence_regrasp', {})
        self.needle_radius = float(em.get('needle_radius_m', 0.016))
        self.arc_min_deg = float(em.get('needle_arc_min_deg', -75.0))
        self.arc_max_deg = float(em.get('needle_arc_max_deg', 75.0))
        self.min_tip_above_surf = float(em.get('min_tip_above_deformed_surface_m', 0.0055))
        self.min_emerged_arc = float(em.get('min_emerged_arc_length_m', 0.0090))
        self.min_embedded_arc = float(em.get('min_embedded_arc_length_m', 0.0110))
        self.exit_y_margin = float(em.get('exit_side_y_margin_m', 0.0040))
        self.tip_excl_margin = float(em.get('tip_exclusion_margin_m', 0.0048))
        self.min_regrasp_clr = float(em.get('min_regrasp_surface_clearance_m', 0.0025))
        self.extract_clr_margin = float(em.get('extraction_clear_margin_m', 0.0015))

        # Precompute 151 local arc samples & tangents for exact curved needle evaluation
        self._arc_phis_deg = np.linspace(self.arc_min_deg, self.arc_max_deg, 151)
        phis_rad = np.radians(self._arc_phis_deg)
        self._arc_pts_local = np.column_stack([
            np.zeros_like(phis_rad),
            self.needle_radius * np.sin(phis_rad),
            -self.needle_radius * np.cos(phis_rad),
        ])
        self._arc_tans_local = np.column_stack([
            np.zeros_like(phis_rad),
            np.cos(phis_rad),
            np.sin(phis_rad),
        ])
        self._arc_step_m = self.needle_radius * float(np.radians(
            (self.arc_max_deg - self.arc_min_deg) / (len(self._arc_phis_deg) - 1)
        ))

        self.n_nodes = len(self.nodes_rest)
        self.n_dofs = 3 * self.n_nodes
        self._build_and_factorize_stiffness()

        # Interaction state
        self.punctured = False
        self.shaft_embedded = False
        self.entry_point: Optional[np.ndarray] = None
        self.prev_tip_xyz: Optional[np.ndarray] = None
        self.prev_centroid_xyz: Optional[np.ndarray] = None
        self.u_current = np.zeros((self.n_nodes, 3), dtype=np.float64)
        self.puncture_count = 0
        self.exit_count = 0
        self.rest_incision_gap_mm = self._compute_incision_opening_mm(self.nodes_rest)

    def _build_and_factorize_stiffness(self) -> None:
        """Assemble exact 3D P1 tetrahedral stiffness matrix K and factorize free DoFs."""
        E, nu = self.E, self.nu
        lam = E * nu / ((1.0 + nu) * (1.0 - 2.0 * nu))
        mu = E / (2.0 * (1.0 + nu))
        D = np.array([
            [lam + 2 * mu, lam,          lam,          0,  0,  0],
            [lam,          lam + 2 * mu, lam,          0,  0,  0],
            [lam,          lam,          lam + 2 * mu, 0,  0,  0],
            [0,            0,            0,            mu, 0,  0],
            [0,            0,            0,            0,  mu, 0],
            [0,            0,            0,            0,  0,  mu],
        ], dtype=np.float64)

        n_tets = len(self.tets)
        rows = np.empty(n_tets * 144, dtype=np.int32)
        cols = np.empty(n_tets * 144, dtype=np.int32)
        vals = np.empty(n_tets * 144, dtype=np.float64)

        B = np.zeros((6, 12), dtype=np.float64)
        ptr = 0
        for e in range(n_tets):
            ids = self.tets[e]
            p = self.nodes_rest[ids]  # (4, 3)
            M = np.ones((4, 4), dtype=np.float64)
            M[:, 1:] = p
            det = np.linalg.det(M)
            vol = abs(det) / 6.0
            invM = np.linalg.inv(M)
            # Shape function gradients: dN_a/dx = invM[1, a], dN_a/dy = invM[2, a], dN_a/dz = invM[3, a]
            B.fill(0.0)
            for a in range(4):
                bx, by, bz = invM[1, a], invM[2, a], invM[3, a]
                c0 = 3 * a
                B[0, c0] = bx
                B[1, c0 + 1] = by
                B[2, c0 + 2] = bz
                B[3, c0] = by; B[3, c0 + 1] = bx
                B[4, c0 + 1] = bz; B[4, c0 + 2] = by
                B[5, c0] = bz; B[5, c0 + 2] = bx
            Ke = vol * (B.T @ D @ B)
            dofs = np.array([3 * n + k for n in ids for k in range(3)], dtype=np.int32)
            rr, cc = np.meshgrid(dofs, dofs, indexing='ij')
            rows[ptr:ptr + 144] = rr.ravel()
            cols[ptr:ptr + 144] = cc.ravel()
            vals[ptr:ptr + 144] = Ke.ravel()
            ptr += 144

        K_full = coo_matrix((vals, (rows, cols)), shape=(self.n_dofs, self.n_dofs)).tocsc()

        fixed_mask = np.zeros(self.n_dofs, dtype=bool)
        for nid in self.fixed_nodes:
            fixed_mask[3 * nid:3 * nid + 3] = True
        self.free_dofs = np.where(~fixed_mask)[0]
        self.K_free = K_full[self.free_dofs, :][:, self.free_dofs].tocsc()
        self._lu = splu(self.K_free)

    def _solve_displacement(self, f_ext_nodes: np.ndarray) -> np.ndarray:
        """Solve K_free * u_free = f_free in ~2 ms and return (N, 3) nodal displacements."""
        f_flat = f_ext_nodes.reshape(-1)
        u_free = self._lu.solve(f_flat[self.free_dofs])
        u_flat = np.zeros(self.n_dofs, dtype=np.float64)
        u_flat[self.free_dofs] = u_free
        u = u_flat.reshape((self.n_nodes, 3))
        # Clamp extreme linear-FEM strains for physical boundedness
        mags = np.linalg.norm(u, axis=1, keepdims=True)
        scale = np.where(mags > self.max_disp, self.max_disp / np.maximum(mags, 1e-12), 1.0)
        return u * scale

    def _compute_incision_opening_mm(self, coords: np.ndarray) -> float:
        if len(self.lip_neg) == 0:
            return 0.0
        gaps = np.linalg.norm(coords[self.lip_pos] - coords[self.lip_neg], axis=1)
        return float(np.max(gaps) * 1000.0)

    def _patch_weights(self, pt_xyz: np.ndarray, candidate_nodes: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        pts = self.nodes_rest[candidate_nodes]
        d2 = np.sum((pts - pt_xyz) ** 2, axis=1)
        w = np.exp(-d2 / (2.0 * self.r_contact ** 2))
        mask = w > 0.02
        if not np.any(mask):
            idx_min = int(np.argmin(d2))
            return np.array([candidate_nodes[idx_min]]), np.array([1.0])
        sel_nodes = candidate_nodes[mask]
        sel_w = w[mask]
        sel_w /= np.sum(sel_w)
        return sel_nodes, sel_w

    def reset(self) -> None:
        self.punctured = False
        self.shaft_embedded = False
        self.entry_point = None
        self.prev_tip_xyz = None
        self.prev_centroid_xyz = None
        self.u_current.fill(0.0)

    @staticmethod
    def _quat_to_rot(q: np.ndarray) -> np.ndarray:
        """Convert quaternion [x, y, z, w] to 3x3 rotation matrix."""
        qx, qy, qz, qw = [float(v) for v in q]
        n = (qx * qx + qy * qy + qz * qz + qw * qw) ** 0.5
        if n < 1e-9:
            return np.eye(3, dtype=np.float64)
        qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
        return np.array([
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw),     2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw),     1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw),     2 * (qy * qz + qx * qw),     1 - 2 * (qx * qx + qy * qy)],
        ], dtype=np.float64)

    def local_deformed_surface_z(self, x: float, y: float, deformed_nodes: Optional[np.ndarray] = None) -> float:
        """Evaluate local deformed FEM silicone top surface Z(x, y) via Gaussian interpolation."""
        coords = (self.nodes_rest + self.u_current) if deformed_nodes is None else deformed_nodes
        top_pts = coords[self.top_nodes]
        dx = top_pts[:, 0] - x
        dy = top_pts[:, 1] - y
        d2 = dx * dx + dy * dy
        sigma2 = (0.010) ** 2  # 10 mm kernel matches mesh spacing (~10 mm)
        w = np.exp(-d2 / (2.0 * sigma2))
        s = float(np.sum(w))
        if s < 1e-12:
            return float(top_pts[int(np.argmin(d2)), 2])
        return float(np.dot(w, top_pts[:, 2]) / s)

    def evaluate_needle_emergence(
        self,
        needle_origin: np.ndarray,
        needle_quat: np.ndarray,
        deformed_nodes: Optional[np.ndarray] = None,
    ) -> Dict[str, object]:
        """Compute live FEM-aware needle emergence, embedded support arc, and dynamic regrasp candidate."""
        origin = np.asarray(needle_origin, dtype=np.float64)
        R = self._quat_to_rot(needle_quat)
        pts_w = (R @ self._arc_pts_local.T).T + origin
        tans_w = (R @ self._arc_tans_local.T).T
        coords = (self.nodes_rest + self.u_current) if deformed_nodes is None else deformed_nodes

        tip_w = pts_w[-1]
        swage_w = pts_w[0]
        tip_surf_z = self.local_deformed_surface_z(float(tip_w[0]), float(tip_w[1]), coords)
        tip_above_m = float(tip_w[2] - tip_surf_z)

        # Evaluate local deformed surface height along needle arc (vectorized over pad footprint)
        top_pts = coords[self.top_nodes]
        in_xy = (np.abs(pts_w[:, 0] - self.cx) <= self.hx) & (np.abs(pts_w[:, 1] - self.cy) <= self.hy)
        local_z_arr = np.full(len(pts_w), self.z_top, dtype=np.float64)
        if np.any(in_xy):
            # Evaluate at every 5th sample and interpolate for <0.15 ms speed
            sample_idx = np.arange(0, len(pts_w), 5)
            z_samp = np.array([
                self.local_deformed_surface_z(float(pts_w[i, 0]), float(pts_w[i, 1]), coords)
                for i in sample_idx
            ])
            local_z_arr = np.interp(np.arange(len(pts_w)), sample_idx, z_samp)

        # Embedded points inside deformable silicone volume [z_bot, local_z_deformed]
        embedded_mask = in_xy & (pts_w[:, 2] >= self.z_bot - 0.001) & (pts_w[:, 2] <= local_z_arr)
        embedded_arc_m = float(np.sum(embedded_mask) * self._arc_step_m)
        embedded_centroid = (
            np.mean(pts_w[embedded_mask], axis=0) if np.any(embedded_mask) else tip_w.copy()
        )

        # Contiguous emerged segment starting at sharp tip (idx = -1) moving backward on exit side
        emerged_indices = []
        for idx in range(len(pts_w) - 1, -1, -1):
            if (
                pts_w[idx, 1] > (self.inc_y + self.exit_y_margin)
                and pts_w[idx, 2] > local_z_arr[idx]
            ):
                emerged_indices.append(idx)
            else:
                break
        emerged_exit_arc_m = float(len(emerged_indices) * self._arc_step_m)

        # Candidate dynamic regrasp point on emerged exit-side shaft:
        # Must be >= tip_exclusion_margin_m from sharp tip AND >= min_regrasp_surface_clearance_m above deformed surface
        cand_valid = False
        cand_xyz = None
        cand_tan = None
        cand_phi_deg = None
        cand_clr_mm = 0.0
        best_score = -1e9
        for rank, idx in enumerate(emerged_indices):
            dist_from_tip_m = rank * self._arc_step_m
            if dist_from_tip_m < self.tip_excl_margin:
                continue
            clr_m = float(pts_w[idx, 2] - local_z_arr[idx])
            if clr_m < self.min_regrasp_clr:
                continue
            # Prefer a point ~5.5-8.0 mm back from sharp tip with high clearance above deformed silicone
            score = clr_m * 2.0 - abs(dist_from_tip_m - 0.0065)
            if score > best_score:
                best_score = score
                cand_valid = True
                cand_xyz = pts_w[idx].copy()
                cand_tan = tans_w[idx].copy()
                cand_tan /= max(1e-9, float(np.linalg.norm(cand_tan)))
                cand_phi_deg = float(self._arc_phis_deg[idx])
                cand_clr_mm = clr_m * 1000.0

        all_extracted = bool(np.all(pts_w[:, 2] > (local_z_arr + self.extract_clr_margin)))
        tip_emerged_sufficiently = bool(
            (tip_above_m >= self.min_tip_above_surf)
            and (emerged_exit_arc_m >= self.min_emerged_arc)
            and cand_valid
        )
        tissue_support_stable = bool(embedded_arc_m >= self.min_embedded_arc)

        return {
            'needle_origin_m': [round(float(v), 5) for v in origin],
            'needle_quat_xyzw': [round(float(v), 5) for v in needle_quat],
            'tip_xyz_m': [round(float(v), 5) for v in tip_w],
            'swage_xyz_m': [round(float(v), 5) for v in swage_w],
            'local_deformed_surface_z_m': round(tip_surf_z, 5),
            'tip_above_deformed_surface_mm': round(tip_above_m * 1000.0, 3),
            'emerged_exit_arc_mm': round(emerged_exit_arc_m * 1000.0, 3),
            'embedded_arc_mm': round(embedded_arc_m * 1000.0, 3),
            'embedded_centroid_m': [round(float(v), 5) for v in embedded_centroid],
            'tip_emerged_sufficiently': tip_emerged_sufficiently,
            'tissue_support_stable': tissue_support_stable,
            'candidate_regrasp_valid': cand_valid,
            'candidate_regrasp_xyz_m': [round(float(v), 5) for v in cand_xyz] if cand_valid else None,
            'candidate_regrasp_tangent': [round(float(v), 5) for v in cand_tan] if cand_valid else None,
            'candidate_regrasp_phi_deg': round(cand_phi_deg, 2) if cand_valid else None,
            'candidate_regrasp_clearance_mm': round(cand_clr_mm, 3),
            'all_needle_extracted': all_extracted,
            'min_arc_z_m': round(float(np.min(pts_w[:, 2])), 5),
        }

    def step(
        self,
        tip_xyz: np.ndarray,
        tip_tangent: Optional[np.ndarray] = None,
        dt: float = 0.04,
        needle_origin: Optional[np.ndarray] = None,
        needle_quat: Optional[np.ndarray] = None,
    ) -> FEMStepResult:
        """Advance 3D FEM silicone deformation and compute needle reaction wrench."""
        t0 = time.perf_counter()
        tip = np.asarray(tip_xyz, dtype=np.float64)
        if self.prev_tip_xyz is None or dt <= 1e-6:
            vel = np.zeros(3, dtype=np.float64)
        else:
            vel = (tip - self.prev_tip_xyz) / dt
        self.prev_tip_xyz = tip.copy()

        within_xy = (abs(tip[0] - self.cx) <= self.hx) and (abs(tip[1] - self.cy) <= self.hy)
        local_z_top = (
            self.local_deformed_surface_z(float(tip[0]), float(tip[1]))
            if within_xy else self.z_top
        )
        f_nodes = np.zeros((self.n_nodes, 3), dtype=np.float64)
        f_react = np.zeros(3, dtype=np.float64)
        t_react = np.zeros(3, dtype=np.float64)
        indent_mm = 0.0
        pen_mm = 0.0
        regime = 'FREE_SPACE'
        in_contact = False

        # Evaluate full curved needle embedded arc if full pose was supplied
        emb_arc_mm = 0.0
        emb_centroid = tip.copy()
        if needle_origin is not None and needle_quat is not None:
            em_info = self.evaluate_needle_emergence(needle_origin, needle_quat)
            emb_arc_mm = float(em_info['embedded_arc_mm'])
            emb_centroid = np.array(em_info['embedded_centroid_m'], dtype=np.float64)

        if within_xy:
            depth = local_z_top - tip[2]  # >0 when at or below local deformed surface

            if not self.punctured:
                if depth >= 0.0 and tip[2] >= self.z_bot - 0.002 and not self.shaft_embedded:
                    in_contact = True
                    regime = 'SURFACE_INDENTATION'
                    indent_mm = depth * 1000.0
                    # Compute exact FEM local normal stiffness at the contact patch
                    s_nodes, s_w = self._patch_weights(np.array([tip[0], tip[1], self.z_top]), self.top_nodes)
                    f_unit = np.zeros((self.n_nodes, 3), dtype=np.float64)
                    f_unit[s_nodes, 2] = -s_w  # 1 N downward on silicone
                    u_unit = self._solve_displacement(f_unit)
                    # Weighted vertical compliance under 1 N load
                    compliance_z = max(1e-6, float(-np.sum(s_w * u_unit[s_nodes, 2])))
                    k_eff = 1.0 / compliance_z  # N/m from true 3D FEM stiffness!
                    f_normal = k_eff * depth

                    if f_normal >= self.f_puncture:
                        # PHYSICAL PUNCTURE THRESHOLD REACHED!
                        self.punctured = True
                        self.shaft_embedded = True
                        self.puncture_count += 1
                        self.entry_point = tip.copy()
                        regime = 'PENETRATION_AND_TRAVERSAL'
                        pen_mm = depth * 1000.0
                        # Post-puncture force drop to steady cutting + sliding resistance
                        f_react = np.array([0.0, 0.0, self.f_cut + 0.35 * self.f_puncture])
                        f_nodes[s_nodes, 2] = -f_react[2] * s_w
                    else:
                        f_react = np.array([0.0, 0.0, f_normal])
                        f_nodes[s_nodes, 2] = -f_normal * s_w
                elif self.shaft_embedded and emb_arc_mm >= 2.0:
                    # Tip has emerged, but curved needle body is STILL inside silicone (release/regrasp/pull)!
                    in_contact = True
                    regime = 'SHAFT_TRAVERSAL_AND_EXTRACTION'
                    pen_mm = max(0.0, (local_z_top - float(emb_centroid[2])) * 1000.0)
                    c_vel = (
                        np.zeros(3, dtype=np.float64)
                        if (self.prev_centroid_xyz is None or dt <= 1e-6)
                        else (emb_centroid - self.prev_centroid_xyz) / dt
                    )
                    c_spd = float(np.linalg.norm(c_vel))
                    emb_frac = min(1.0, emb_arc_mm / 25.0)
                    # Shaft sliding friction + gentle elastic retention force during extraction
                    if c_spd > 2e-4:
                        f_react = -(self.mu_slide * 0.95 * emb_frac) * (c_vel / c_spd)
                    else:
                        # Static tissue clamping support opposing needle weight (0.049 N) while held by silicone
                        f_react = np.array([0.0, 0.0, 0.049 * max(0.3, emb_frac)], dtype=np.float64)
                    t_react = np.cross(np.array([0.0, 0.006, 0.0]), f_react)
                    all_free_nodes = np.setdiff1d(np.arange(self.n_nodes), self.fixed_nodes)
                    v_nodes, v_w = self._patch_weights(emb_centroid, all_free_nodes)
                    f_nodes[v_nodes, :] = -np.outer(v_w, f_react)
                else:
                    self.shaft_embedded = False
            else:
                # Currently inside tissue (PENETRATION_AND_TRAVERSAL)
                if tip[2] > local_z_top + 0.0020:
                    # Needle tip emerged cleanly above deformed silicone surface -> EXIT_BREAKTHROUGH
                    self.punctured = False
                    self.exit_count += 1
                    regime = 'EXIT_BREAKTHROUGH'
                    self.shaft_embedded = (emb_arc_mm >= 2.0)
                    in_contact = self.shaft_embedded
                    if in_contact:
                        f_react = np.array([0.0, 0.0, -0.18], dtype=np.float64)
                        all_free_nodes = np.setdiff1d(np.arange(self.n_nodes), self.fixed_nodes)
                        v_nodes, v_w = self._patch_weights(emb_centroid, all_free_nodes)
                        f_nodes[v_nodes, :] = -np.outer(v_w, f_react)
                else:
                    in_contact = True
                    self.shaft_embedded = True
                    regime = 'PENETRATION_AND_TRAVERSAL'
                    pen_mm = max(0.0, depth * 1000.0)
                    speed = float(np.linalg.norm(vel))
                    v_dir = vel / speed if speed > 1e-4 else (
                        np.asarray(tip_tangent, dtype=np.float64) / max(1e-6, float(np.linalg.norm(tip_tangent)))
                        if tip_tangent is not None else np.array([0.0, 1.0, 0.0])
                    )

                    # 1. Axial cutting + Coulomb sliding friction opposing motion
                    f_axial = -(self.f_cut + self.mu_slide * 0.8) * v_dir
                    # 2. Lateral tissue restoring force + exit tenting when approaching opposite surface
                    f_lat = np.zeros(3, dtype=np.float64)
                    if self.entry_point is not None:
                        dx_lat = tip[0] - self.entry_point[0]
                        f_lat[0] = -self.k_lat * dx_lat
                    if tip[1] > self.inc_y and vel[2] > 0.0 and depth < 0.004:
                        f_lat[2] = -self.f_exit_tent * max(0.0, 1.0 - depth / 0.004)

                    f_react = f_axial + f_lat
                    t_react = np.cross(np.array([0.0, 0.008, 0.0]), f_react)

                    all_free_nodes = np.setdiff1d(np.arange(self.n_nodes), self.fixed_nodes)
                    v_nodes, v_w = self._patch_weights(tip, all_free_nodes)
                    f_nodes[v_nodes, :] = -np.outer(v_w, f_react)
        else:
            self.shaft_embedded = False

        self.prev_centroid_xyz = emb_centroid.copy()

        if in_contact:
            u_target = self._solve_displacement(f_nodes)
            # First-order viscoelastic relaxation blending
            self.u_current = 0.75 * u_target + 0.25 * self.u_current
        else:
            self.u_current *= 0.65
            if np.max(np.abs(self.u_current)) < 1e-6:
                self.u_current.fill(0.0)

        deformed = self.nodes_rest + self.u_current
        disp_mag = np.linalg.norm(self.u_current, axis=1)
        max_def_mm = float(np.max(disp_mag) * 1000.0)
        inc_open_mm = self._compute_incision_opening_mm(deformed)
        solve_ms = (time.perf_counter() - t0) * 1000.0

        return FEMStepResult(
            regime=regime,
            punctured=self.punctured,
            in_contact=in_contact,
            indentation_depth_mm=round(indent_mm, 3),
            penetration_depth_mm=round(pen_mm, 3),
            reaction_force_n=f_react,
            reaction_torque_nm=t_react,
            max_deformation_mm=round(max_def_mm, 3),
            incision_opening_mm=round(inc_open_mm, 3),
            solver_time_ms=round(solve_ms, 3),
            deformed_nodes=deformed,
            nodal_disp_mag=disp_mag,
        )
