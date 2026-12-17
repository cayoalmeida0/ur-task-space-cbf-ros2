"""Testes unitarios do backend padrao de distancias diferenciaveis UAIbot."""

from __future__ import annotations

import math
import numpy as np
import pytest

from ur_cbf_control.box_obstacle_cbf import (
    BoxObstacleDistances,
    formulate_box_obstacle_cbf,
)
from ur_cbf_control.collision_spheres import primitive_surface_signed_distance
from ur_cbf_control.cylinder_obstacle_cbf import (
    CylinderObstacleDistances,
    formulate_cylinder_obstacle_cbf,
)
from ur_cbf_control.headless_sim import (
    DEFAULT_INITIAL_JOINT_POSITIONS,
    load_cartesian_position_defaults,
    summarize_batch,
)
from ur_cbf_control.kinematics import KinematicsError, UaibotKinematics
from ur_cbf_control.qp_control import BoxConstrainedQpSolver, QpControlError
from ur_cbf_control.self_collision_cbf import (
    SelfCollisionDistances,
    formulate_self_collision_cbf,
)
from ur_cbf_control.task_frames import get_task_frame_spec
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    DEFAULT_UAIBOT_DISTANCE_EPS,
    DEFAULT_UAIBOT_DISTANCE_H,
    DEFAULT_UAIBOT_DISTANCE_MODE,
    UaibotCollisionSceneCache,
    UaibotDistanceBackendError,
    UaibotDistanceConfig,
    _compute_dist_safe,
    evaluate_uaibot_box_obstacle_distances,
    evaluate_uaibot_cylinder_obstacle_distances,
    resolve_distance_backend,
    resolve_uaibot_distance_mode,
)
from ur_cbf_control.workspace_boundary import formulate_workspace_boundary_cbf


def _create_ur3e_rg2_kinematics() -> UaibotKinematics:
    pytest.importorskip("uaibot")
    defaults = load_cartesian_position_defaults()
    spec = get_task_frame_spec("rg2")
    return UaibotKinematics.create(
        ur_type="ur3e",
        model_joint_names=tuple(defaults["model_joint_names"]),
        eef_offset_xyz=spec.eef_offset_xyz,
        eef_offset_rpy=spec.eef_offset_rpy,
        mode="python",
    )


def _cylinder_surface_sdf(
    point: np.ndarray,
    *,
    center_xy: np.ndarray,
    radius: float,
    z_min: float,
    z_max: float,
) -> float:
    radial_gap = float(np.linalg.norm(point[:2] - center_xy)) - radius
    axial_gap = max(z_min - float(point[2]), float(point[2]) - z_max)
    if radial_gap >= 0.0 and axial_gap >= 0.0:
        return math.hypot(radial_gap, axial_gap)
    return max(radial_gap, axial_gap)


def test_distance_backend_defaults_and_validation():
    assert DEFAULT_DISTANCE_BACKEND == "uaibot"
    assert DEFAULT_UAIBOT_DISTANCE_MODE == "auto"
    assert DEFAULT_UAIBOT_DISTANCE_H == pytest.approx(0.001)
    assert DEFAULT_UAIBOT_DISTANCE_EPS == pytest.approx(0.0005)

    assert resolve_distance_backend("uaibot") == "uaibot"
    assert resolve_distance_backend("uaibot", "") == "uaibot"
    assert resolve_distance_backend("uaibot", "uaibot") == "uaibot"

    with pytest.raises(UaibotDistanceBackendError, match="removido"):
        resolve_distance_backend("analytic")
    with pytest.raises(UaibotDistanceBackendError, match="removido"):
        resolve_distance_backend("uaibot", "analytic")
    with pytest.raises(UaibotDistanceBackendError):
        resolve_distance_backend("invalid")
    with pytest.raises(UaibotDistanceBackendError):
        resolve_distance_backend("uaibot", "bad_override")

    assert resolve_uaibot_distance_mode("auto", cpp_available=True) == "c++"
    assert resolve_uaibot_distance_mode("auto", cpp_available=False) == "python"
    assert resolve_uaibot_distance_mode("python", cpp_available=True) == "python"
    with pytest.raises(UaibotDistanceBackendError):
        resolve_uaibot_distance_mode("c++", cpp_available=False)

    cfg = UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005)
    assert cfg.effective_params(cpp_available=True)[:3] == ("c++", 0.001, 0.0005)
    # Em modo Python, h e eps sao automaticamente zerados por restricao do UAIbot 1.2.7.
    assert cfg.effective_params(cpp_available=False)[:3] == ("python", 0.0, 0.0)

    with pytest.raises(UaibotDistanceBackendError):
        UaibotDistanceConfig(h=-0.001)
    with pytest.raises(UaibotDistanceBackendError):
        UaibotDistanceConfig(eps=-0.0005)
    with pytest.raises(UaibotDistanceBackendError):
        UaibotDistanceConfig(tolerance=0.0)
    with pytest.raises(UaibotDistanceBackendError):
        UaibotDistanceConfig(max_iterations=0)


def test_uaibot_evaluators_return_standard_structures_and_surface_parity():
    ub = pytest.importorskip("uaibot")
    kin = _create_ur3e_rg2_kinematics()
    q = np.array([0.20, -1.35, 1.40, -1.60, -1.50, 0.25], dtype=float)
    eucl_cfg = UaibotDistanceConfig(mode="auto", h=0.0, eps=0.0, tolerance=1e-6, max_iterations=80)

    # Backend analytic deve ser recusado com erro claro diretamente em kinematics.
    with pytest.raises(KinematicsError, match="removido"):
        kin.evaluate_cylinder_obstacle(
            q, center_xy=[0.35, 0.0], radius=0.08, height=0.15, backend="analytic"
        )
    with pytest.raises(KinematicsError, match="removido"):
        kin.evaluate_box_obstacle(
            q, center=[0.35, 0.0, 0.17], size=[0.04, 0.04, 0.04], backend="analytic"
        )

    cyl_dist = kin.evaluate_cylinder_obstacle(
        q,
        center_xy=[0.35, 0.0],
        radius=0.08,
        height=0.15,
        uaibot_config=eucl_cfg,
    )
    box_dist = kin.evaluate_box_obstacle(
        q,
        center=[0.30, -0.18, 0.02],
        size=[0.08, 0.08, 0.04],
        uaibot_config=eucl_cfg,
        cache_key="drop_box",
    )
    # Cubo rotacionado 45 graus em Z via quaternion [x, y, z, w].
    yaw = math.pi / 4.0
    quat = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    cube_dist = kin.evaluate_box_obstacle(
        q,
        center=[0.35, 0.0, 0.17],
        size=[0.04, 0.04, 0.04],
        excluded_pair_labels=["link_5_obj_6", "link_5_obj_7"],
        uaibot_config=eucl_cfg,
        orientation=quat,
        cache_key="cube",
    )
    self_dist = kin.evaluate_self_collision(
        q,
        tolerance=1e-3,
        max_iterations=20,
        distance_mode="auto",
        h=0.001,
        eps=0.0005,
    )

    assert isinstance(cyl_dist, CylinderObstacleDistances)
    assert isinstance(box_dist, BoxObstacleDistances)
    assert isinstance(cube_dist, BoxObstacleDistances)
    assert isinstance(self_dist, SelfCollisionDistances)
    assert cyl_dist.count == 19
    assert box_dist.count == 19
    assert cube_dist.count == 17
    assert "link_5_obj_6__cube" not in cube_dist.pair_labels

    # Verifica paridade geometrica sobre a superficie real das 19 primitivas.
    _, dh_list = kin.robot.jac_geo(q, "dh", mode="python")
    idx = 0
    for link_idx, link in enumerate(kin.robot.links):
        dh = np.asarray(dh_list[link_idx], dtype=float)
        for primitive, attached in link.col_objects:
            world = dh @ np.asarray(attached, dtype=float)
            robot_sdf = abs(
                primitive_surface_signed_distance(
                    primitive, world, cyl_dist.first_witness_points[idx]
                )
            )
            obs_sdf = _cylinder_surface_sdf(
                cyl_dist.second_witness_points[idx],
                center_xy=np.array((0.35, 0.0)),
                radius=0.08,
                z_min=0.0,
                z_max=0.15,
            )
            assert robot_sdf < 1e-4
            assert abs(obs_sdf) < 1e-4
            assert np.linalg.norm(
                cyl_dist.first_witness_points[idx]
                - cyl_dist.second_witness_points[idx]
            ) == pytest.approx(cyl_dist.distances[idx], abs=1e-4)
            idx += 1
    assert ub is not None


def test_uaibot_jacobians_match_central_finite_differences():
    pytest.importorskip("uaibot")
    kin = _create_ur3e_rg2_kinematics()
    q_test = np.array([0.25, -1.35, 1.40, -1.60, -1.50, 0.20], dtype=float)
    eps_fd = 2e-4

    # Valida tanto GAP diferenciavel (1 mm; 0,5 mm) em C++ quanto Euclidiano em Python.
    configs = [
        UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005, tolerance=1e-9, max_iterations=400),
        UaibotDistanceConfig(mode="python", h=0.0, eps=0.0, tolerance=1e-9, max_iterations=400),
    ]
    for cfg in configs:
        kin._ensure_distance_cache().clear_warm_start()
        cyl0 = kin.evaluate_cylinder_obstacle(
            q_test,
            center_xy=[0.19, -0.08],
            radius=0.08,
            height=0.27,
            backend="uaibot",
            uaibot_config=cfg,
        )
        box0 = kin.evaluate_box_obstacle(
            q_test,
            center=[0.30, -0.18, 0.02],
            size=[0.08, 0.08, 0.04],
            backend="uaibot",
            uaibot_config=cfg,
            cache_key="drop_box_fd",
        )
        J_cyl_fd = np.zeros_like(cyl0.jacobian)
        J_box_fd = np.zeros_like(box0.jacobian)
        for j in range(6):
            qp = q_test.copy()
            qp[j] += eps_fd
            qm = q_test.copy()
            qm[j] -= eps_fd
            kin._ensure_distance_cache().clear_warm_start()
            cyl_p = kin.evaluate_cylinder_obstacle(
                qp, center_xy=[0.19, -0.08], radius=0.08, height=0.27,
                backend="uaibot", uaibot_config=cfg,
            )
            kin._ensure_distance_cache().clear_warm_start()
            cyl_m = kin.evaluate_cylinder_obstacle(
                qm, center_xy=[0.19, -0.08], radius=0.08, height=0.27,
                backend="uaibot", uaibot_config=cfg,
            )
            J_cyl_fd[:, j] = (cyl_p.distances - cyl_m.distances) / (2.0 * eps_fd)

            kin._ensure_distance_cache().clear_warm_start()
            box_p = kin.evaluate_box_obstacle(
                qp, center=[0.30, -0.18, 0.02], size=[0.08, 0.08, 0.04],
                backend="uaibot", uaibot_config=cfg, cache_key="drop_box_fd",
            )
            kin._ensure_distance_cache().clear_warm_start()
            box_m = kin.evaluate_box_obstacle(
                qm, center=[0.30, -0.18, 0.02], size=[0.08, 0.08, 0.04],
                backend="uaibot", uaibot_config=cfg, cache_key="drop_box_fd",
            )
            J_box_fd[:, j] = (box_p.distances - box_m.distances) / (2.0 * eps_fd)

        assert float(np.max(np.abs(cyl0.jacobian - J_cyl_fd))) < 1e-3
        assert float(np.max(np.abs(box0.jacobian - J_box_fd))) < 1e-3


def test_cylinder_axis_singularity_never_produces_nan():
    ub = pytest.importorskip("uaibot")
    cyl = ub.Cylinder(htm=ub.Utils.trn([0.0, 0.0, 0.135]), radius=0.08, height=0.27)
    box = ub.Box(htm=ub.Utils.trn([0.0, 0.0, 0.31]), width=0.09, depth=0.07, height=0.06)

    # Semente exatamente sobre o eixo local x=y=0 do cilindro que disparava NaN
    # na chamada direta a Utils.compute_dist.
    on_axis_seed = np.array((0.0, 0.0, 0.31), dtype=float)
    for mode, h_val, eps_val in (("c++", 0.001, 0.0005), ("python", 0.0, 0.0)):
        resolved_mode = resolve_uaibot_distance_mode(mode)
        eff_h = 0.0 if resolved_mode == "python" else h_val
        eff_eps = 0.0 if resolved_mode == "python" else eps_val
        p1, p2, d = _compute_dist_safe(
            ub.Utils,
            box,
            cyl,
            p_a_init=on_axis_seed,
            fallback_center=on_axis_seed,
            tolerance=1e-5,
            max_iterations=50,
            h=eff_h,
            eps=eff_eps,
            mode=resolved_mode,
        )
        assert np.all(np.isfinite(p1))
        assert np.all(np.isfinite(p2))
        assert math.isfinite(d)
        assert d > 0.0


def test_shared_scene_cache_calls_jac_geo_once_and_syncs_rg2_width():
    pytest.importorskip("uaibot")
    kin = _create_ur3e_rg2_kinematics()
    cache = kin._ensure_distance_cache()
    q = np.array(DEFAULT_INITIAL_JOINT_POSITIONS, dtype=float)
    cfg = UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005)

    calls = 0
    original_jac_geo = kin.robot.jac_geo

    def counting_jac_geo(*args, **kwargs):
        nonlocal calls
        calls += 1
        return original_jac_geo(*args, **kwargs)

    kin.robot.jac_geo = counting_jac_geo
    try:
        kin.evaluate_cylinder_obstacle(
            q, center_xy=[0.35, 0.0], radius=0.08, height=0.15,
            backend="uaibot", uaibot_config=cfg,
        )
        kin.evaluate_box_obstacle(
            q, center=[0.35, 0.0, 0.17], size=[0.04, 0.04, 0.04],
            backend="uaibot", uaibot_config=cfg, cache_key="cube",
        )
        kin.evaluate_box_obstacle(
            q, center=[0.30, -0.18, 0.02], size=[0.08, 0.08, 0.04],
            backend="uaibot", uaibot_config=cfg, cache_key="drop_box",
        )
        kin.evaluate_self_collision(
            q, tolerance=1e-3, max_iterations=20, distance_mode="auto", h=0.001, eps=0.0005
        )
        assert calls == 1

        # Alterar abertura da RG2 deve sincronizar o cache e alterar a distancia das pontas.
        kin.set_gripper_width(0.01)
        d_closed = kin.evaluate_box_obstacle(
            q, center=[0.0, -0.44, 0.69], size=[0.04, 0.04, 0.04],
            backend="uaibot", uaibot_config=cfg, cache_key="cube_rg2",
        )
        kin.set_gripper_width(0.10)
        d_open = kin.evaluate_box_obstacle(
            q, center=[0.0, -0.44, 0.69], size=[0.04, 0.04, 0.04],
            backend="uaibot", uaibot_config=cfg, cache_key="cube_rg2",
        )
        tip_idx = d_closed.pair_labels.index("link_5_obj_6__cube")
        assert abs(d_open.distances[tip_idx] - d_closed.distances[tip_idx]) > 0.01
        assert cache._cached_q is not None
    finally:
        kin.robot.jac_geo = original_jac_geo


def test_extreme_03_is_feasible_in_both_uaibot_gap_and_euclidean():
    pytest.importorskip("uaibot")
    defaults = load_cartesian_position_defaults()
    kin = _create_ur3e_rg2_kinematics()
    q0 = np.asarray(DEFAULT_INITIAL_JOINT_POSITIONS, dtype=float)
    state0 = kin.evaluate(q0)
    v_nom = np.clip(np.array((0.19, -0.08, 0.29)) - np.asarray(state0.position), -0.08, 0.08)
    target_vel6 = np.concatenate((v_nom, np.zeros(3)))

    solver = BoxConstrainedQpSolver(
        absolute_tolerance=defaults["qp_absolute_tolerance"],
        relative_tolerance=defaults["qp_relative_tolerance"],
        max_iterations=defaults["qp_max_iterations"],
        time_limit=defaults["qp_time_limit"],
        polishing=defaults["qp_polishing"],
    )
    cbf_ws = formulate_workspace_boundary_cbf(
        state0.position,
        state0.translational_jacobian,
        bounds=defaults["workspace_bounds"],
        safety_margin=0.05,
        gain=5.0,
    )

    for cfg in (
        UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005),
        UaibotDistanceConfig(mode="auto", h=0.0, eps=0.0),
    ):
        cbf_self = formulate_self_collision_cbf(
            kin.evaluate_self_collision(
                q0,
                tolerance=cfg.tolerance,
                max_iterations=cfg.max_iterations,
                distance_mode=cfg.mode,
                h=cfg.h,
                eps=cfg.eps,
            ),
            safe_distance=0.01,
            gain=5.0,
        )
        cbf_cyl_u = formulate_cylinder_obstacle_cbf(
            kin.evaluate_cylinder_obstacle(
                q0, center_xy=[0.19, -0.08], radius=0.08, height=0.27,
                uaibot_config=cfg,
            ),
            safe_distance=0.01,
            gain=5.0,
        )
        cbf_cube_u = formulate_box_obstacle_cbf(
            kin.evaluate_box_obstacle(
                q0, center=[0.19, -0.08, 0.29], size=[0.04, 0.04, 0.04],
                uaibot_config=cfg, cache_key="cube",
            ),
            safe_distance=0.005,
            gain=5.0,
        )
        assert cbf_cyl_u.minimum_barrier > 0.04
        qdot, diag = solver.solve(
            jacobian=state0.geometric_jacobian,
            task_velocity=target_vel6,
            damping=defaults["damping"],
            max_abs_joint_velocity=defaults["complex_max_abs_joint_velocity"],
            cbf_matrix=np.vstack((cbf_self.matrix, cbf_ws.matrix, cbf_cyl_u.matrix, cbf_cube_u.matrix)),
            cbf_lower_bound=np.concatenate((cbf_self.lower_bound, cbf_ws.lower_bound, cbf_cyl_u.lower_bound, cbf_cube_u.lower_bound)),
        )
        assert diag.status == "solved"
        assert float(np.linalg.norm(qdot)) > 0.10


def test_uaibot_recovers_monotonically_when_starting_with_negative_barrier():
    pytest.importorskip("uaibot")
    defaults = load_cartesian_position_defaults()
    kin = _create_ur3e_rg2_kinematics()
    solver = BoxConstrainedQpSolver(
        absolute_tolerance=defaults["qp_absolute_tolerance"],
        relative_tolerance=defaults["qp_relative_tolerance"],
        max_iterations=defaults["qp_max_iterations"],
        time_limit=defaults["qp_time_limit"],
        polishing=defaults["qp_polishing"],
    )
    # Ponta da RG2 a ~3,2 mm do topo da mesa do extreme_03 (d_safe=10 mm -> h < 0).
    q_sim = np.array([0.2454, -1.3714, -0.6957, -2.5679, 1.5873, 0.0], dtype=float)
    v_down = np.array([0.0, 0.0, -0.08, 0.0, 0.0, 0.0], dtype=float)
    gap_cfg = UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005)

    d_history: list[float] = []
    for step in range(10):
        st = kin.evaluate(q_sim)
        cyl_cbf = formulate_cylinder_obstacle_cbf(
            kin.evaluate_cylinder_obstacle(
                q_sim, center_xy=[0.19, -0.08], radius=0.08, height=0.27,
                backend="uaibot", uaibot_config=gap_cfg,
            ),
            safe_distance=0.01,
            gain=5.0,
        )
        if step == 0:
            assert cyl_cbf.minimum_barrier < 0.0
        d_history.append(cyl_cbf.minimum_distance)
        qdot, diag = solver.solve(
            jacobian=st.geometric_jacobian,
            task_velocity=v_down,
            damping=defaults["damping"],
            max_abs_joint_velocity=defaults["complex_max_abs_joint_velocity"],
            cbf_matrix=cyl_cbf.matrix,
            cbf_lower_bound=cyl_cbf.lower_bound,
        )
        assert diag.status == "solved"
        q_sim = q_sim + 0.02 * qdot

    final_cyl = kin.evaluate_cylinder_obstacle(
        q_sim, center_xy=[0.19, -0.08], radius=0.08, height=0.27,
        backend="uaibot", uaibot_config=gap_cfg,
    )
    d_history.append(final_cyl.minimum_distance)

    # Distancia cresce monotonicamente mesmo com comando nominal empurrando para baixo,
    # recuperando mais de 50% da violacao inicial |h_0| em 0,20 s (10 passos a 50 Hz).
    assert all(b > a for a, b in zip(d_history, d_history[1:]))
    initial_violation = 0.01 - d_history[0]
    assert d_history[-1] - d_history[0] > 0.5 * initial_violation


def test_yaml_launchers_and_headless_default_to_uaibot_and_reject_analytic():
    from pathlib import Path
    from ur_cbf_control.headless_sim import (
        HeadlessRunConfig,
        build_original_scenarios,
        compute_run_config_fingerprint,
        run_headless_scenario,
    )

    pkg_root = Path(__file__).resolve().parents[1]
    defaults = load_cartesian_position_defaults()
    assert defaults["distance_backend"] == "uaibot"
    assert defaults["cylinder_distance_backend"] == ""
    assert defaults["cube_distance_backend"] == ""
    assert defaults["drop_box_distance_backend"] == ""
    assert defaults["self_collision_distance_mode"] == "auto"
    assert defaults["uaibot_distance_mode"] == "auto"
    assert defaults["uaibot_distance_h"] == pytest.approx(0.001)
    assert defaults["uaibot_distance_eps"] == pytest.approx(0.0005)

    for rel in (
        "launch/cartesian_position.launch.py",
        "launch/manipulation_matrix.launch.py",
        "ur_cbf_control/cartesian_position_test.py",
    ):
        text = (pkg_root / rel).read_text(encoding="utf-8")
        assert '"distance_backend"' in text
        assert '"uaibot_distance_h"' in text
        assert '"uaibot_distance_eps"' in text
        assert '"self_collision_distance_mode"' in text

    scenario = build_original_scenarios()[0]
    with pytest.raises(UaibotDistanceBackendError, match="removido"):
        compute_run_config_fingerprint(
            HeadlessRunConfig(scenario=scenario, distance_backend="analytic")
        )
    fp_default_gap = compute_run_config_fingerprint(HeadlessRunConfig(scenario=scenario))
    fp_explicit_gap = compute_run_config_fingerprint(
        HeadlessRunConfig(
            scenario=scenario,
            distance_backend="uaibot",
            uaibot_distance_h=0.001,
            uaibot_distance_eps=0.0005,
        )
    )
    fp_u_eucl = compute_run_config_fingerprint(
        HeadlessRunConfig(
            scenario=scenario,
            distance_backend="uaibot",
            uaibot_distance_h=0.0,
            uaibot_distance_eps=0.0,
        )
    )
    assert fp_default_gap == fp_explicit_gap
    assert fp_default_gap != fp_u_eucl

    # Smoke curto do harness headless com defaults (UAIbot GAP) + metricas de regularidade.
    pytest.importorskip("uaibot")
    res = run_headless_scenario(
        HeadlessRunConfig(
            scenario=scenario,
            position_gain=3.0,
            max_control_duration=0.4,
        )
    )
    assert res["distance_backend"]["global"] == "uaibot"
    assert res["distance_backend"]["cylinder"] == "uaibot"
    assert res["distance_backend"]["cube"] == "uaibot"
    assert res["distance_backend"]["self_collision_distance_mode"] == "auto"
    assert res["distance_backend"]["uaibot_distance_h"] == pytest.approx(0.001)
    assert res["qp"]["infeasible_or_error_count"] == 0
    assert "timeseries" not in res
    reg = res["command_regularity"]
    assert reg["samples"] == res["control_steps"] - 1
    assert reg["mean_dqdot_dt_rad_s2"] is not None
    assert reg["mean_dqdot_dt_rad_s2"] >= 0.0
    assert reg["rms_dqdot_dt_rad_s2"] >= reg["mean_dqdot_dt_rad_s2"] - 1e-12
    assert reg["max_dqdot_dt_rad_s2"] >= reg["p95_dqdot_dt_rad_s2"] - 1e-12
    batch_summary = summarize_batch([res])
    assert batch_summary["command_regularity"]["runs_with_samples"] == 1
    assert batch_summary["command_regularity"]["mean_dqdot_dt_rad_s2"] == pytest.approx(
        reg["mean_dqdot_dt_rad_s2"]
    )


def test_headless_record_timeseries_opt_in_and_csv_export(tmp_path):
    import csv
    from ur_cbf_control.headless_sim import (
        TIMESERIES_CSV_COLUMNS,
        HeadlessRunConfig,
        build_original_scenarios,
        compute_run_config_fingerprint,
        run_headless_scenario,
        write_timeseries_csv_atomic,
    )

    pytest.importorskip("uaibot")
    scenario = build_original_scenarios()[0]
    fp_off = compute_run_config_fingerprint(
        HeadlessRunConfig(scenario=scenario, record_timeseries=False)
    )
    fp_on = compute_run_config_fingerprint(
        HeadlessRunConfig(scenario=scenario, record_timeseries=True)
    )
    assert fp_off != fp_on

    res = run_headless_scenario(
        HeadlessRunConfig(
            scenario=scenario,
            position_gain=3.0,
            distance_backend="uaibot",
            self_collision_distance_mode="auto",
            uaibot_distance_mode="auto",
            uaibot_distance_h=0.001,
            uaibot_distance_eps=0.0005,
            max_control_duration=0.3,
            record_timeseries=True,
        )
    )
    rows = res["timeseries"]
    assert len(rows) >= 10
    assert rows[0]["t_s"] == pytest.approx(0.0)
    assert all(b["t_s"] > a["t_s"] for a, b in zip(rows, rows[1:]))
    for col in TIMESERIES_CSV_COLUMNS:
        assert col in rows[0]
    assert rows[0]["qp_status"] == "solved"
    assert rows[0]["h_cylinder_mm"] is not None
    assert rows[0]["dqdot_dt_norm_rad_s2"] is None
    assert rows[1]["dqdot_dt_norm_rad_s2"] is not None
    assert rows[1]["dqdot_dt_norm_rad_s2"] >= 0.0

    csv_path = write_timeseries_csv_atomic(tmp_path / "ts.csv", rows)
    with csv_path.open("r", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        assert tuple(reader.fieldnames or ()) == TIMESERIES_CSV_COLUMNS
        loaded = list(reader)
    assert len(loaded) == len(rows)
