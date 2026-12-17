import numpy as np
import pytest

from ur_cbf_control.box_obstacle_cbf import (
    _signed_distance_and_gradient,
    evaluate_box_obstacle_distances,
    formulate_box_obstacle_cbf,
)
from ur_cbf_control.collision_spheres import (
    primitive_bounding_radius,
    primitive_surface_signed_distance,
)
from ur_cbf_control.uaibot_collision_model import (
    configure_ur3e_rg2_project_collision_model,
)


class Ball:
    radius = 0.01


class Link:
    def __init__(self):
        self.col_objects = [(Ball(), np.eye(4))]


class Robot:
    links = [Link()]

    def jac_geo(self, _q, _axis, mode="python"):
        assert mode == "python"
        jacobian = np.zeros((6, 1))
        jacobian[0, 0] = 1.0
        transform = np.eye(4)
        transform[0, 3] = 0.10
        return [jacobian], [transform]


def test_box_obstacle_distance_has_a_differential_constraint():
    distances = evaluate_box_obstacle_distances(
        Robot(),
        [0.0],
        center=[0.0, 0.0, 0.0],
        size=[0.04, 0.04, 0.04],
        geometry_source="test",
    )
    constraints = formulate_box_obstacle_cbf(
        distances,
        safe_distance=0.005,
        gain=5.0,
    )

    assert distances.count == 1
    assert distances.distances[0] == pytest.approx(0.07)
    np.testing.assert_allclose(distances.first_witness_points[0], [0.09, 0.0, 0.0])
    np.testing.assert_allclose(distances.second_witness_points[0], [0.02, 0.0, 0.0])
    assert np.linalg.norm(
        distances.first_witness_points[0] - distances.second_witness_points[0]
    ) == pytest.approx(distances.distances[0])
    assert constraints.matrix.shape == (1, 1)
    assert constraints.matrix[0, 0] > 0.0
    assert constraints.lower_bound[0] < 0.0


def test_box_signed_distance_uses_the_closest_face_inside_the_cube():
    distance, gradient, closest = _signed_distance_and_gradient(
        np.array((0.0, 0.0, 0.015)),
        center=np.zeros(3),
        half_extents=np.array((0.02, 0.02, 0.02)),
    )

    assert distance == pytest.approx(-0.005)
    np.testing.assert_allclose(gradient, (0.0, 0.0, 1.0))
    np.testing.assert_allclose(closest, (0.0, 0.0, 0.02))


def test_box_obstacle_can_exclude_intentional_fingertip_contact_pairs():
    robot = Robot()
    robot.links[0].col_objects.append((Ball(), np.eye(4)))

    distances = evaluate_box_obstacle_distances(
        robot,
        [0.0],
        center=[0.0, 0.0, 0.0],
        size=[0.04, 0.04, 0.04],
        geometry_source="test",
        excluded_pair_labels=["link_0_obj_0"],
    )

    assert distances.count == 1
    assert distances.pair_labels == ("link_0_obj_1__cube",)


def test_box_witness_lies_on_exact_oriented_box_and_cylinder_surfaces():
    class Box:
        width = 0.09
        depth = 0.07
        height = 0.06

    class Cylinder:
        radius = 0.021
        height = 0.04

    palm_box = Box()
    tip_cylinder = Cylinder()

    palm_tf = np.eye(4)
    palm_tf[:3, 3] = (0.0, 0.0, 0.15)
    tip_angle = np.deg2rad(30.0)
    tip_tf = np.array(
        (
            (np.cos(tip_angle), 0.0, np.sin(tip_angle), 0.10),
            (0.0, 1.0, 0.0, 0.01),
            (-np.sin(tip_angle), 0.0, np.cos(tip_angle), 0.09),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=float,
    )

    class GripperLink:
        def __init__(self):
            self.col_objects = [
                (palm_box, palm_tf),
                (tip_cylinder, tip_tf),
            ]

    class GripperRobot:
        links = [GripperLink()]

        def jac_geo(self, _q, _axis, mode="python"):
            assert mode == "python"
            return [np.zeros((6, 1))], [np.eye(4)]

    drop_center = np.array((0.0, 0.0, 0.02))
    drop_size = np.array((0.08, 0.08, 0.04))
    distances = evaluate_box_obstacle_distances(
        GripperRobot(),
        [0.0],
        center=drop_center,
        size=drop_size,
        geometry_source="test",
    )

    # Palma (h=0.06 -> meia-altura 0.03) centrada em z=0.15 acima da caixa
    # (topo em z=0.04): face inferior real esta em z=0.12, nao na esfera
    # envolvente (0.15 - 0.06442 = 0.08558, que flutuava 34.4 mm fora da caixa).
    np.testing.assert_allclose(
        distances.first_witness_points[0], [0.0, 0.0, 0.12], atol=1e-12
    )
    np.testing.assert_allclose(
        distances.second_witness_points[0], [0.0, 0.0, 0.04], atol=1e-12
    )
    assert primitive_surface_signed_distance(
        palm_box, palm_tf, distances.first_witness_points[0]
    ) == pytest.approx(0.0, abs=1e-12)
    assert primitive_surface_signed_distance(
        tip_cylinder, tip_tf, distances.first_witness_points[1]
    ) == pytest.approx(0.0, abs=1e-12)
    for idx in (0, 1):
        obs_sdf, _, _ = _signed_distance_and_gradient(
            distances.second_witness_points[idx],
            center=drop_center,
            half_extents=0.5 * drop_size,
        )
        assert obs_sdf == pytest.approx(0.0, abs=1e-12)
        phys_dist = float(
            np.linalg.norm(
                distances.first_witness_points[idx]
                - distances.second_witness_points[idx]
            )
        )
        assert phys_dist + 1e-9 >= distances.distances[idx]
    # CBF do QP mantem conservadorismo da esfera envolvente.
    assert distances.distances[0] == pytest.approx(
        (0.15 - 0.04) - primitive_bounding_radius(palm_box)
    )


def test_ur3e_rg2_all_primitives_box_witnesses_touch_exact_surfaces():
    uaibot = pytest.importorskip("uaibot")
    robot = uaibot.Robot.create_ur_ur3e()
    configure_ur3e_rg2_project_collision_model(robot, uaibot)

    for obs_center, obs_size in (
        (np.array((0.30, -0.18, 0.02)), np.array((0.08, 0.08, 0.04))),
        (np.array((0.35, 0.0, 0.17)), np.array((0.04, 0.04, 0.04))),
    ):
        q = (0.25, -1.40, 1.50, -1.65, -1.57, 0.25)
        distances = evaluate_box_obstacle_distances(
            robot,
            q,
            center=obs_center,
            size=obs_size,
            geometry_source="test",
        )
        _, dh_list = robot.jac_geo(np.asarray(q, dtype=float), "dh", mode="python")
        idx = 0
        for link_idx, link in enumerate(robot.links):
            dh = np.asarray(dh_list[link_idx], dtype=float)
            for primitive, attached in link.col_objects:
                world = dh @ np.asarray(attached, dtype=float)
                robot_sdf = primitive_surface_signed_distance(
                    primitive, world, distances.first_witness_points[idx]
                )
                obs_sdf, _, _ = _signed_distance_and_gradient(
                    distances.second_witness_points[idx],
                    center=obs_center,
                    half_extents=0.5 * obs_size,
                )
                assert abs(robot_sdf) < 1e-12
                assert abs(obs_sdf) < 1e-12
                phys = float(
                    np.linalg.norm(
                        distances.first_witness_points[idx]
                        - distances.second_witness_points[idx]
                    )
                )
                assert phys + 1e-9 >= distances.distances[idx]
                idx += 1
        assert idx == 19
