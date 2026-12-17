"""Testes da formulacao CBF e avaliacao UAIbot para obstaculo cilindrico."""

import math
import numpy as np
import pytest

from ur_cbf_control.collision_spheres import primitive_surface_signed_distance
from ur_cbf_control.cylinder_obstacle_cbf import (
    CylinderObstacleCbfError,
    CylinderObstacleDistances,
    formulate_cylinder_obstacle_cbf,
)
from ur_cbf_control.uaibot_collision_model import (
    configure_ur3e_rg2_project_collision_model,
)
from ur_cbf_control.uaibot_distance_backend import (
    UaibotDistanceConfig,
    evaluate_uaibot_cylinder_obstacle_distances,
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
    lower_gap = z_min - float(point[2])
    upper_gap = float(point[2]) - z_max
    axial_gap = max(lower_gap, upper_gap)
    if radial_gap >= 0.0 and axial_gap >= 0.0:
        return math.hypot(radial_gap, axial_gap)
    return max(radial_gap, axial_gap)


def test_formulate_cylinder_obstacle_cbf_builds_first_order_constraint():
    distances = CylinderObstacleDistances(
        distances=np.array((0.08, 0.02)),
        jacobian=np.array(((1.0, 0.0), (0.0, -2.0))),
        pair_labels=("link_0_obj_0__cylinder", "link_5_obj_6__cylinder"),
        first_witness_points=np.array(((0.1, 0.0, 0.2), (0.3, 0.0, 0.17))),
        second_witness_points=np.array(((0.08, 0.0, 0.15), (0.3, 0.0, 0.15))),
        geometry_source="test",
        evaluation_time=0.001,
    )
    constraints = formulate_cylinder_obstacle_cbf(
        distances,
        safe_distance=0.03,
        gain=5.0,
    )

    assert constraints.count == 2
    assert constraints.minimum_distance == pytest.approx(0.02)
    assert constraints.minimum_barrier == pytest.approx(-0.01)
    np.testing.assert_allclose(constraints.barrier_values, (0.05, -0.01))
    np.testing.assert_allclose(constraints.lower_bound, (-0.25, 0.05))
    record = constraints.to_record()
    assert record["closest_pair"] == "link_5_obj_6__cylinder"


def test_formulate_cylinder_obstacle_cbf_rejects_invalid_inputs():
    valid = CylinderObstacleDistances(
        distances=np.array((0.05,)),
        jacobian=np.array(((1.0, 0.0),)),
        pair_labels=("link_0_obj_0__cylinder",),
        first_witness_points=np.zeros((1, 3)),
        second_witness_points=np.zeros((1, 3)),
        geometry_source="test",
    )
    with pytest.raises(CylinderObstacleCbfError):
        formulate_cylinder_obstacle_cbf(valid, safe_distance=0.0, gain=5.0)
    with pytest.raises(CylinderObstacleCbfError):
        formulate_cylinder_obstacle_cbf(valid, safe_distance=0.01, gain=-1.0)

    bad_jac = CylinderObstacleDistances(
        distances=np.array((0.05, 0.06)),
        jacobian=np.array(((1.0, 0.0),)),
        pair_labels=("a", "b"),
        first_witness_points=np.zeros((2, 3)),
        second_witness_points=np.zeros((2, 3)),
        geometry_source="test",
    )
    with pytest.raises(CylinderObstacleCbfError):
        formulate_cylinder_obstacle_cbf(bad_jac, safe_distance=0.01, gain=5.0)


@pytest.mark.parametrize(
    "cfg",
    [
        UaibotDistanceConfig(mode="auto", h=0.001, eps=0.0005, tolerance=1e-5, max_iterations=60),
        UaibotDistanceConfig(mode="auto", h=0.0, eps=0.0, tolerance=1e-6, max_iterations=80),
    ],
)
def test_ur3e_rg2_cylinder_distances_and_witnesses_via_uaibot(cfg):
    uaibot = pytest.importorskip("uaibot")
    robot = uaibot.Robot.create_ur_ur3e()
    configure_ur3e_rg2_project_collision_model(robot, uaibot)

    for q in (
        (0.0, -1.57, 1.57, -1.57, -1.57, 0.0),
        (0.45, -1.20, 1.35, -1.72, -1.57, 0.50),
    ):
        distances = evaluate_uaibot_cylinder_obstacle_distances(
            robot,
            q,
            center_xy=[0.35, 0.0],
            radius=0.08,
            height=0.15,
            uaibot_module=uaibot,
            config=cfg,
        )
        constraints = formulate_cylinder_obstacle_cbf(
            distances,
            safe_distance=0.01,
            gain=5.0,
        )
        assert distances.count == 19
        assert constraints.matrix.shape == (19, 6)
        assert np.all(np.isfinite(constraints.matrix))
        assert np.all(np.isfinite(constraints.lower_bound))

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
                    obs_sdf = _cylinder_surface_sdf(
                        distances.second_witness_points[idx],
                        center_xy=np.array((0.35, 0.0)),
                        radius=0.08,
                        z_min=0.0,
                        z_max=0.15,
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
