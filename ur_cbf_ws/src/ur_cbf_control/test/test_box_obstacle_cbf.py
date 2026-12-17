"""Testes da formulacao CBF e avaliacao UAIbot para obstaculo em caixa."""

import math
import numpy as np
import pytest

from ur_cbf_control.box_obstacle_cbf import (
    BoxObstacleCbfError,
    BoxObstacleDistances,
    formulate_box_obstacle_cbf,
)
from ur_cbf_control.collision_spheres import primitive_surface_signed_distance
from ur_cbf_control.uaibot_collision_model import (
    configure_ur3e_rg2_project_collision_model,
)
from ur_cbf_control.uaibot_distance_backend import (
    UaibotDistanceConfig,
    evaluate_uaibot_box_obstacle_distances,
)


def _box_surface_sdf(
    point: np.ndarray,
    *,
    center: np.ndarray,
    half_extents: np.ndarray,
) -> float:
    gap = np.abs(point - center) - half_extents
    outside = float(np.linalg.norm(np.maximum(gap, 0.0)))
    inside = min(float(np.max(gap)), 0.0)
    return outside + inside


def test_formulate_box_obstacle_cbf_builds_first_order_constraint():
    distances = BoxObstacleDistances(
        distances=np.array((0.07, 0.002)),
        jacobian=np.array(((1.0, 0.0), (0.0, -1.5))),
        pair_labels=("link_0_obj_0__cube", "link_5_obj_3__cube"),
        first_witness_points=np.array(((0.09, 0.0, 0.0), (0.022, 0.0, 0.0))),
        second_witness_points=np.array(((0.02, 0.0, 0.0), (0.02, 0.0, 0.0))),
        geometry_source="test",
        evaluation_time=0.001,
    )
    constraints = formulate_box_obstacle_cbf(
        distances,
        safe_distance=0.005,
        gain=5.0,
    )

    assert constraints.count == 2
    assert constraints.minimum_distance == pytest.approx(0.002)
    assert constraints.minimum_barrier == pytest.approx(-0.003)
    np.testing.assert_allclose(constraints.barrier_values, (0.065, -0.003))
    np.testing.assert_allclose(constraints.lower_bound, (-0.325, 0.015))
    assert constraints.to_record()["closest_pair"] == "link_5_obj_3__cube"


def test_formulate_box_obstacle_cbf_rejects_invalid_inputs():
    valid = BoxObstacleDistances(
        distances=np.array((0.05,)),
        jacobian=np.array(((1.0, 0.0),)),
        pair_labels=("link_0_obj_0__cube",),
        first_witness_points=np.zeros((1, 3)),
        second_witness_points=np.zeros((1, 3)),
        geometry_source="test",
    )
    with pytest.raises(BoxObstacleCbfError):
        formulate_box_obstacle_cbf(valid, safe_distance=0.0, gain=5.0)
    with pytest.raises(BoxObstacleCbfError):
        formulate_box_obstacle_cbf(valid, safe_distance=0.005, gain=0.0)


@pytest.mark.parametrize(
    "cfg",
    [
        UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005, tolerance=1e-5, max_iterations=60),
        UaibotDistanceConfig(mode="auto", h=0.0, eps=0.0, tolerance=1e-6, max_iterations=80),
    ],
)
def test_ur3e_rg2_box_distances_exclusions_and_witnesses_via_uaibot(cfg):
    uaibot = pytest.importorskip("uaibot")
    robot = uaibot.Robot.create_ur_ur3e()
    configure_ur3e_rg2_project_collision_model(robot, uaibot)

    q = (0.25, -1.40, 1.50, -1.65, -1.57, 0.25)
    for obs_center, obs_size in (
        (np.array((0.30, -0.18, 0.02)), np.array((0.08, 0.08, 0.04))),
        (np.array((0.35, 0.0, 0.17)), np.array((0.04, 0.04, 0.04))),
    ):
        distances = evaluate_uaibot_box_obstacle_distances(
            robot,
            q,
            center=obs_center,
            size=obs_size,
            uaibot_module=uaibot,
            config=cfg,
            cache_key="box_test",
        )
        assert distances.count == 19
        constraints = formulate_box_obstacle_cbf(
            distances,
            safe_distance=0.005,
            gain=5.0,
        )
        assert constraints.matrix.shape == (19, 6)
        assert np.all(np.isfinite(constraints.matrix))

        if cfg.h == 0.0 and cfg.eps == 0.0:
            _, dh_list = robot.jac_geo(np.asarray(q, dtype=float), "dh", mode="python")
            idx = 0
            for link_idx, link in enumerate(robot.links):
                dh = np.asarray(dh_list[link_idx], dtype=float)
                for primitive, attached in link.col_objects:
                    world = dh @ np.asarray(attached, dtype=float)
                    robot_sdf = primitive_surface_signed_distance(
                        primitive, world, distances.first_witness_points[idx]
                    )
                    obs_sdf = _box_surface_sdf(
                        distances.second_witness_points[idx],
                        center=obs_center,
                        half_extents=0.5 * obs_size,
                    )
                    assert abs(robot_sdf) < 1e-4
                    assert abs(obs_sdf) < 1e-4
                    phys = float(
                        np.linalg.norm(
                            distances.first_witness_points[idx]
                            - distances.second_witness_points[idx]
                        )
                    )
                    assert phys == pytest.approx(distances.distances[idx], abs=1e-4)
                    idx += 1
            assert idx == 19

    # Exclusao de falanges/pontas da RG2 e suporte a orientacao rotacionada
    yaw = math.pi / 4.0
    quat = (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
    excluded = ("link_5_obj_4", "link_5_obj_5", "link_5_obj_6", "link_5_obj_7")
    filtered = evaluate_uaibot_box_obstacle_distances(
        robot,
        q,
        center=(0.35, 0.0, 0.17),
        size=(0.04, 0.04, 0.04),
        uaibot_module=uaibot,
        config=cfg,
        orientation=quat,
        excluded_pair_labels=excluded,
        cache_key="cube_rot",
    )
    assert filtered.count == 15
    for pair_id in excluded:
        assert f"{pair_id}__cube" not in filtered.pair_labels
