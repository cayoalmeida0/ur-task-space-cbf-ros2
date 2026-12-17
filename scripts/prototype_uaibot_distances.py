#!/usr/bin/env python3
"""Prototipo medido da Etapa 1: distancias diferenciaveis UAIbot em todas as CBFs.

Executa de forma deterministica e reprodutivel (sem ROS/Gazebo):
1) Verificacao da API UAIbot 1.2.7 (CPP_SO_FOUND, divergencia de cpp_robot);
2) Comparacao OSQP no extreme_03 em q0 (analitico vs UAIbot Eucl/GAP);
3) Recuperacao real com h < 0 (10 passos a 50 Hz sob comando nominal contra a mesa);
4) Sensibilidade dos parametros GAP (h, eps) e checagem de Jacobiano por diferencas finitas;
5) Benchmark de 100 ciclos a 50 Hz (orcamento de 20,0 ms) para as 3 CBFs + autocolisao.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np
import uaibot as ub

REPO_ROOT = Path(__file__).resolve().parents[1]
CONTROL_PKG_SRC = REPO_ROOT / "ur_cbf_ws" / "src" / "ur_cbf_control"
if str(CONTROL_PKG_SRC) not in sys.path:
    sys.path.insert(0, str(CONTROL_PKG_SRC))

from ur_cbf_control.box_obstacle_cbf import formulate_box_obstacle_cbf
from ur_cbf_control.cylinder_obstacle_cbf import formulate_cylinder_obstacle_cbf
from ur_cbf_control.headless_sim import (
    DEFAULT_INITIAL_JOINT_POSITIONS,
    load_cartesian_position_defaults,
)
from ur_cbf_control.kinematics import UaibotKinematics
from ur_cbf_control.qp_control import BoxConstrainedQpSolver, QpControlError
from ur_cbf_control.self_collision_cbf import _skew, formulate_self_collision_cbf
from ur_cbf_control.task_frames import get_task_frame_spec
from ur_cbf_control.workspace_boundary import formulate_workspace_boundary_cbf


class SharedUaibotRobotPrimitives:
    """Atualiza DH/Jacobianos e primitivas reutilizaveis uma unica vez por ciclo."""

    def __init__(self, robot: Any) -> None:
        self.robot = robot
        self.reusable_by_link = [
            [prim.copy() for prim, _ in link.col_objects]
            for link in robot.links
        ]
        self.attached_by_link = [
            [np.asarray(att, dtype=float) for _, att in link.col_objects]
            for link in robot.links
        ]
        self.primitive_count = sum(len(objs) for objs in self.reusable_by_link)

    def update(self, q: np.ndarray) -> tuple[list[np.ndarray], list[np.ndarray]]:
        jacs, dhs = self.robot.jac_geo(q, "dh", mode="python")
        dhs_np = [np.asarray(d, dtype=float) for d in dhs]
        jacs_np = [np.asarray(j, dtype=float) for j in jacs]
        for li, link_objs in enumerate(self.reusable_by_link):
            dh = dhs_np[li]
            for oi, pc in enumerate(link_objs):
                pc.set_ani_frame(dh @ self.attached_by_link[li][oi])
                # Evita crescimento ilimitado do historico interno de animacao.
                pc._frames = pc._frames[-1:]
        return jacs_np, dhs_np

    def evaluate_obstacle(
        self,
        jacs_np: list[np.ndarray],
        dhs_np: list[np.ndarray],
        obs_obj: Any,
        *,
        h: float = 0.0,
        eps: float = 0.0,
        mode: str = "c++",
        tol: float = 5e-4,
        no_iter_max: int = 20,
        warm_points: np.ndarray | None = None,
        label_suffix: str = "obstacle",
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, tuple[str, ...]]:
        n_q = jacs_np[0].shape[1]
        dists = np.empty(self.primitive_count, dtype=float)
        J = np.empty((self.primitive_count, n_q), dtype=float)
        w1 = np.empty((self.primitive_count, 3), dtype=float)
        w2 = np.empty((self.primitive_count, 3), dtype=float)
        labels: list[str] = []
        idx = 0
        for li, link_objs in enumerate(self.reusable_by_link):
            dh_pos = dhs_np[li][:3, 3]
            J_link = jacs_np[li]
            for oi, pc in enumerate(link_objs):
                p_init = (
                    warm_points[idx].reshape(3, 1)
                    if warm_points is not None
                    else None
                )
                pa, pb, d, _ = ub.Utils.compute_dist(
                    pc,
                    obs_obj,
                    p_a_init=p_init,
                    tol=tol,
                    no_iter_max=no_iter_max,
                    h=h,
                    eps=eps,
                    mode=mode,
                )
                p1 = np.asarray(pa, dtype=float).reshape(-1)
                p2 = np.asarray(pb, dtype=float).reshape(-1)
                d_val = float(d)
                if not (
                    np.all(np.isfinite(p1))
                    and np.all(np.isfinite(p2))
                    and math.isfinite(d_val)
                ):
                    # Retry com semente fora do eixo de simetria (evita NaN em Cylinder.projection).
                    fallback = (
                        np.asarray(pc.htm, dtype=float)[:3, 3]
                        + np.array((0.023, -0.019, 0.017))
                    ).reshape(3, 1)
                    pa, pb, d, _ = ub.Utils.compute_dist(
                        pc,
                        obs_obj,
                        p_a_init=fallback,
                        tol=tol,
                        no_iter_max=no_iter_max,
                        h=h,
                        eps=eps,
                        mode=mode,
                    )
                    p1 = np.asarray(pa, dtype=float).reshape(-1)
                    p2 = np.asarray(pb, dtype=float).reshape(-1)
                    d_val = float(d)
                J_p1 = J_link[:3, :] - _skew(p1 - dh_pos) @ J_link[3:6, :]
                J[idx] = (
                    ((p1 - p2).reshape(1, 3) @ J_p1 / d_val).reshape(-1)
                    if d_val > 1e-9
                    else 0.0
                )
                dists[idx] = d_val
                w1[idx] = p1
                w2[idx] = p2
                labels.append(f"link_{li}_obj_{oi}__{label_suffix}")
                idx += 1
        return dists, J, w1, w2, tuple(labels)

    def evaluate_self_collision(
        self,
        jacs_np: list[np.ndarray],
        dhs_np: list[np.ndarray],
        *,
        h: float = 0.0,
        eps: float = 0.0,
        mode: str = "c++",
        tol: float = 1e-3,
        no_iter_max: int = 20,
    ) -> int:
        pairs = 0
        n_links = len(self.reusable_by_link)
        for l1 in range(n_links):
            for l2 in range(l1 + 2, n_links):
                for p1 in self.reusable_by_link[l1]:
                    for p2 in self.reusable_by_link[l2]:
                        ub.Utils.compute_dist(
                            p1,
                            p2,
                            tol=tol,
                            no_iter_max=no_iter_max,
                            h=h,
                            eps=eps,
                            mode=mode,
                        )
                        pairs += 1
        return pairs


def run_prototype(cycles: int = 100) -> dict[str, Any]:
    np.random.seed(42)
    defaults = load_cartesian_position_defaults()
    spec = get_task_frame_spec("rg2")
    kin = UaibotKinematics.create(
        ur_type="ur3e",
        model_joint_names=tuple(defaults["model_joint_names"]),
        eef_offset_xyz=spec.eef_offset_xyz,
        eef_offset_rpy=spec.eef_offset_rpy,
        mode="python",
    )
    shared = SharedUaibotRobotPrimitives(kin.robot)
    q0 = np.asarray(DEFAULT_INITIAL_JOINT_POSITIONS, dtype=float)
    state0 = kin.evaluate(q0)
    damping = float(defaults["damping"])
    vmax = float(defaults["complex_max_abs_joint_velocity"])
    solver = BoxConstrainedQpSolver(
        absolute_tolerance=defaults["qp_absolute_tolerance"],
        relative_tolerance=defaults["qp_relative_tolerance"],
        max_iterations=defaults["qp_max_iterations"],
        time_limit=defaults["qp_time_limit"],
        polishing=defaults["qp_polishing"],
    )

    # Extremo 03: mesa h=0.27 em [-0.19, 0.08] cena -> base [0.19, -0.08]
    cyl_center_base = [0.19, -0.08]
    cyl_radius = 0.08
    cyl_height = 0.27
    cube_center_base = [0.19, -0.08, 0.29]
    cube_size = [0.04, 0.04, 0.04]
    drop_center_base = [-0.38, 0.14, 0.02]
    drop_size = [0.08, 0.08, 0.04]

    table_obj = ub.Cylinder(
        htm=ub.Utils.trn([cyl_center_base[0], cyl_center_base[1], cyl_height / 2.0]),
        radius=cyl_radius,
        height=cyl_height,
    )
    cube_obj = ub.Box(
        htm=ub.Utils.trn(cube_center_base),
        width=cube_size[0],
        depth=cube_size[1],
        height=cube_size[2],
    )
    drop_obj = ub.Box(
        htm=ub.Utils.trn(drop_center_base),
        width=drop_size[0],
        depth=drop_size[1],
        height=drop_size[2],
    )

    # 1) Extreme 03 em q0
    target_pos = np.asarray(cube_center_base, dtype=float)
    v_nom = np.clip(1.0 * (target_pos - state0.position), -0.08, 0.08)
    target_vel6 = np.concatenate([v_nom, np.zeros(3)])
    d_self = kin.evaluate_self_collision(q0, tolerance=1e-3, max_iterations=20)
    cbf_self = formulate_self_collision_cbf(d_self, safe_distance=0.01, gain=5.0)
    cbf_ws = formulate_workspace_boundary_cbf(
        state0.position,
        state0.translational_jacobian,
        bounds=defaults["workspace_bounds"],
        safety_margin=0.05,
        gain=5.0,
    )
    d_cyl_ana = kin.evaluate_cylinder_obstacle(
        q0, center_xy=cyl_center_base, radius=cyl_radius, height=cyl_height
    )
    cbf_cyl_ana = formulate_cylinder_obstacle_cbf(
        d_cyl_ana, safe_distance=0.01, gain=5.0
    )
    d_cube_ana = kin.evaluate_box_obstacle(
        q0, center=cube_center_base, size=cube_size
    )
    cbf_cube_ana = formulate_box_obstacle_cbf(
        d_cube_ana, safe_distance=0.005, gain=5.0
    )

    def try_solve(J_task, v_task, A, lb):
        try:
            qd, diag = solver.solve(
                jacobian=J_task,
                task_velocity=v_task,
                damping=damping,
                max_abs_joint_velocity=vmax,
                cbf_matrix=A,
                cbf_lower_bound=lb,
            )
            return {"feasible": True, "status": diag.status, "qdot": qd.tolist(), "qdot_norm": float(np.linalg.norm(qd))}
        except QpControlError as error:
            return {"feasible": False, "status": str(error), "qdot": [0.0] * 6, "qdot_norm": 0.0}

    extreme_03_results: dict[str, Any] = {}
    imin_a = int(np.argmin(cbf_cyl_ana.barrier_values))
    extreme_03_results["analytic"] = {
        "closest_pair": cbf_cyl_ana.pair_labels[imin_a],
        "d_min_mm": float(cbf_cyl_ana.distances[imin_a] * 1000.0),
        "h_min_mm": float(cbf_cyl_ana.barrier_values[imin_a] * 1000.0),
        "jacobian_norm": float(np.linalg.norm(cbf_cyl_ana.matrix[imin_a])),
        "qp": try_solve(
            state0.geometric_jacobian,
            target_vel6,
            np.vstack([cbf_self.matrix, cbf_ws.matrix, cbf_cyl_ana.matrix, cbf_cube_ana.matrix]),
            np.concatenate([cbf_self.lower_bound, cbf_ws.lower_bound, cbf_cyl_ana.lower_bound, cbf_cube_ana.lower_bound]),
        ),
    }

    jn0, dn0 = shared.update(q0)
    for key, mode, h_s, eps_s in (
        ("uaibot_cpp_eucl", "c++", 0.0, 0.0),
        ("uaibot_cpp_gap_1_05mm", "c++", 1e-3, 5e-4),
        ("uaibot_cpp_gap_2_1mm", "c++", 2e-3, 1e-3),
        ("uaibot_python_eucl", "python", 0.0, 0.0),
    ):
        dt, Jt, _, _, lt = shared.evaluate_obstacle(
            jn0, dn0, table_obj, h=h_s, eps=eps_s, mode=mode, label_suffix="cylinder"
        )
        dc, Jc, _, _, _ = shared.evaluate_obstacle(
            jn0, dn0, cube_obj, h=h_s, eps=eps_s, mode=mode, label_suffix="cube"
        )
        ht = dt - 0.01
        imin_u = int(np.argmin(ht))
        extreme_03_results[key] = {
            "closest_pair": lt[imin_u],
            "d_min_mm": float(dt[imin_u] * 1000.0),
            "h_min_mm": float(ht[imin_u] * 1000.0),
            "jacobian_norm": float(np.linalg.norm(Jt[imin_u])),
            "qp": try_solve(
                state0.geometric_jacobian,
                target_vel6,
                np.vstack([cbf_self.matrix, cbf_ws.matrix, Jt, Jc]),
                np.concatenate([cbf_self.lower_bound, cbf_ws.lower_bound, -5.0 * ht, -5.0 * (dc - 0.005)]),
            ),
        }

    # 2) Recuperacao real com h < 0 (garra a ~3.2 mm do topo da mesa do extreme_03)
    q_rec = np.array([0.2454, -1.3714, -0.6957, -2.5679, 1.5873, 0.0], dtype=float)
    st_rec = kin.evaluate(q_rec)
    v_down = np.array([0.0, 0.0, -0.08, 0.0, 0.0, 0.0])
    d_ana_r = kin.evaluate_cylinder_obstacle(
        q_rec, center_xy=cyl_center_base, radius=cyl_radius, height=cyl_height
    )
    cbf_ana_r = formulate_cylinder_obstacle_cbf(d_ana_r, safe_distance=0.01, gain=5.0)
    imin_ra = int(np.argmin(cbf_ana_r.barrier_values))
    recovery_results: dict[str, Any] = {
        "analytic": {
            "closest_pair": cbf_ana_r.pair_labels[imin_ra],
            "d_min_mm": float(cbf_ana_r.distances[imin_ra] * 1000.0),
            "h_min_mm": float(cbf_ana_r.barrier_values[imin_ra] * 1000.0),
            "qp": try_solve(
                st_rec.geometric_jacobian, v_down, cbf_ana_r.matrix, cbf_ana_r.lower_bound
            ),
        }
    }
    for key, h_s, eps_s in (
        ("uaibot_cpp_eucl", 0.0, 0.0),
        ("uaibot_cpp_gap_1_05mm", 1e-3, 5e-4),
    ):
        q_sim = q_rec.copy()
        d_hist_mm: list[float] = []
        first_diag = None
        for step in range(10):
            st_s = kin.evaluate(q_sim)
            j_s, dh_s = shared.update(q_sim)
            ds_s, Js_s, _, _, ls_s = shared.evaluate_obstacle(
                j_s, dh_s, table_obj, h=h_s, eps=eps_s, mode="c++", label_suffix="cylinder"
            )
            hs_s = ds_s - 0.01
            imin_s = int(np.argmin(hs_s))
            if step == 0:
                d_hist_mm.append(round(float(ds_s[imin_s] * 1000.0), 2))
            qd_s, dg_s = solver.solve(
                jacobian=st_s.geometric_jacobian,
                task_velocity=v_down,
                damping=damping,
                max_abs_joint_velocity=vmax,
                cbf_matrix=Js_s,
                cbf_lower_bound=-5.0 * hs_s,
            )
            if step == 0:
                first_diag = {
                    "closest_pair": ls_s[imin_s],
                    "d_min_mm": float(ds_s[imin_s] * 1000.0),
                    "h_min_mm": float(hs_s[imin_s] * 1000.0),
                    "jacobian_norm": float(np.linalg.norm(Js_s[imin_s])),
                    "hdot_m_s": float(Js_s[imin_s] @ qd_s),
                    "required_hdot_m_s": float(-5.0 * hs_s[imin_s]),
                    "qp_status": dg_s.status,
                }
            q_sim = q_sim + 0.02 * qd_s
            j_s2, dh_s2 = shared.update(q_sim)
            ds_s2, _, _, _, _ = shared.evaluate_obstacle(
                j_s2, dh_s2, table_obj, h=h_s, eps=eps_s, mode="c++", label_suffix="cylinder"
            )
            d_hist_mm.append(round(float(np.min(ds_s2) * 1000.0), 2))
        recovery_results[key] = {**first_diag, "d_min_10step_mm": d_hist_mm}

    # 3) Benchmark 50 Hz (cycles)
    qs = [
        q0 + 0.004 * i * np.array([0.4, 0.3, 0.5, -0.3, -0.4, 0.2])
        for i in range(cycles)
    ]

    def stats(values_ms: list[float]) -> dict[str, float]:
        arr = np.asarray(values_ms, dtype=float)
        return {
            "mean_ms": round(float(np.mean(arr)), 3),
            "p95_ms": round(float(np.percentile(arr, 95)), 3),
            "max_ms": round(float(np.max(arr)), 3),
        }

    t_ana_3, t_self_py = [], []
    for qi in qs:
        t0 = time.perf_counter()
        kin.evaluate_cylinder_obstacle(qi, center_xy=cyl_center_base, radius=cyl_radius, height=cyl_height)
        kin.evaluate_box_obstacle(qi, center=cube_center_base, size=cube_size)
        kin.evaluate_box_obstacle(qi, center=drop_center_base, size=drop_size)
        t_ana_3.append((time.perf_counter() - t0) * 1000.0)
        t1 = time.perf_counter()
        kin.evaluate_self_collision(qi, tolerance=1e-3, max_iterations=20)
        t_self_py.append((time.perf_counter() - t1) * 1000.0)

    timing: dict[str, Any] = {
        "cycles": cycles,
        "budget_50hz_ms": 20.0,
        "analytic_3_obstacles": stats(t_ana_3),
        "self_collision_python_current": stats(t_self_py),
        "current_total_4_cbfs_mean_ms": round(
            float(np.mean(t_ana_3) + np.mean(t_self_py)), 3
        ),
    }

    for key, mode, h_s, eps_s in (
        ("uaibot_cpp_eucl_shared", "c++", 0.0, 0.0),
        ("uaibot_cpp_gap_1_05mm_shared", "c++", 1e-3, 5e-4),
        ("uaibot_cpp_gap_2_1mm_shared", "c++", 2e-3, 1e-3),
    ):
        w_t = w_c = w_d = None
        t_sh, t_3, t_sc, t_4 = [], [], [], []
        for qi in qs:
            t0 = time.perf_counter()
            jn, dn = shared.update(qi)
            t1 = time.perf_counter()
            _, _, w_t, _, _ = shared.evaluate_obstacle(jn, dn, table_obj, h=h_s, eps=eps_s, mode=mode, warm_points=w_t)
            _, _, w_c, _, _ = shared.evaluate_obstacle(jn, dn, cube_obj, h=h_s, eps=eps_s, mode=mode, warm_points=w_c)
            _, _, w_d, _, _ = shared.evaluate_obstacle(jn, dn, drop_obj, h=h_s, eps=eps_s, mode=mode, warm_points=w_d)
            t2 = time.perf_counter()
            shared.evaluate_self_collision(jn, dn, h=h_s, eps=eps_s, mode=mode)
            t3 = time.perf_counter()
            t_sh.append((t1 - t0) * 1000.0)
            t_3.append((t2 - t0) * 1000.0)
            t_sc.append((t3 - t2) * 1000.0)
            t_4.append((t3 - t0) * 1000.0)
        timing[key] = {
            "shared_update": stats(t_sh),
            "three_obstacles_total": stats(t_3),
            "self_collision_extra": stats(t_sc),
            "all_four_cbfs_total": stats(t_4),
        }

    return {
        "uaibot_version": getattr(ub, "__version__", "unknown"),
        "cpp_so_found": os.environ.get("CPP_SO_FOUND", "0"),
        "extreme_03_q0": extreme_03_results,
        "genuine_h_negative_recovery": recovery_results,
        "timing_50hz": timing,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Prototipo medido da Etapa 1 (distancias diferenciaveis UAIbot).")
    parser.add_argument("--cycles", type=int, default=100, help="Numero de ciclos para benchmark de 50 Hz.")
    parser.add_argument("--json-out", type=Path, default=None, help="Arquivo opcional para gravar os numeros em JSON.")
    args = parser.parse_args()

    result = run_prototype(cycles=args.cycles)
    print(json.dumps(result, indent=2))
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
