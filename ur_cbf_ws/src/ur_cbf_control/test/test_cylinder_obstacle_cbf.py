import numpy as np
import pytest

from ur_cbf_control.collision_spheres import (
    primitive_bounding_radius,
    primitive_surface_signed_distance,
)
from ur_cbf_control.cylinder_obstacle_cbf import (
    evaluate_cylinder_obstacle_distances,
    formulate_cylinder_obstacle_cbf,
)
from ur_cbf_control.cylinder_obstacle_cbf import _signed_distance_and_gradient
from ur_cbf_control.uaibot_collision_model import (
    configure_ur3e_rg2_project_collision_model,
)


class Cylinder:
    radius = 0.02
    height = 0.10


class Link:
    def __init__(self):
        self.col_objects = [(Cylinder(), np.eye(4))]


class Robot:
    links = [Link()]

    def jac_geo(self, _q, _axis, mode="python"):
        assert mode == "python"
        jacobian = np.zeros((6, 1))
        jacobian[0, 0] = 1.0
        transform = np.eye(4)
        transform[0, 3] = 0.30
        transform[2, 3] = 0.20
        return [jacobian], [transform]


class RobotNearTableTop(Robot):
    def jac_geo(self, _q, _axis, mode="python"):
        jacobians, transforms = super().jac_geo(_q, _axis, mode)
        transforms[0][0, 3] = 0.09
        return jacobians, transforms


class RobotAboveTableCenter(Robot):
    def jac_geo(self, _q, _axis, mode="python"):
        jacobians, transforms = super().jac_geo(_q, _axis, mode)
        transforms[0][0, 3] = 0.0
        transforms[0][2, 3] = 0.20
        return jacobians, transforms


def test_cylinder_obstacle_distance_has_a_differential_constraint():
    distances = evaluate_cylinder_obstacle_distances(
        Robot(),
        [0.0],
        center_xy=[0.0, 0.0],
        radius=0.08,
        height=0.15,
        geometry_source="test",
    )
    constraints = formulate_cylinder_obstacle_cbf(
        distances,
        safe_distance=0.03,
        gain=5.0,
    )

    assert distances.count == 1
    assert distances.distances[0] > 0.0
    assert constraints.matrix.shape == (1, 1)
    assert constraints.lower_bound[0] < 0.0
    assert constraints.matrix[0, 0] > 0.0


def test_table_witness_runs_from_robot_volume_surface_to_physical_top():
    distances = evaluate_cylinder_obstacle_distances(
        RobotAboveTableCenter(),
        [0.0],
        center_xy=[0.0, 0.0],
        radius=0.08,
        height=0.15,
        geometry_source="test",
    )

    primitive_radius = np.sqrt(0.02**2 + (0.10 / 2.0) ** 2)
    world = np.eye(4)
    world[2, 3] = 0.20
    # A tampa inferior real do cilindro vertical (h=0.10) centrado em z=0.20
    # encosta exatamente em z=0.15, nao na esfera envolvente (z=0.14615).
    np.testing.assert_allclose(
        distances.first_witness_points[0],
        [0.0, 0.0, 0.15],
        atol=1e-12,
    )
    np.testing.assert_allclose(
        distances.second_witness_points[0],
        [0.0, 0.0, 0.15],
        atol=1e-12,
    )
    assert primitive_surface_signed_distance(
        Cylinder(), world, distances.first_witness_points[0]
    ) == pytest.approx(0.0, abs=1e-12)
    # A CBF do QP permanece conservadora pela esfera envolvente.
    assert distances.distances[0] == pytest.approx(0.05 - primitive_radius)


def test_cylinder_witness_lies_on_exact_rotated_cylinder_and_box_surfaces():
    class Box:
        width = 0.09
        depth = 0.07
        height = 0.06

    class ArmCylinder:
        def __new__(cls):
            obj = type("Cylinder", (), {"radius": 0.05, "height": 0.20})()
            return obj

    arm_cylinder = ArmCylinder()
    palm_box = Box()

    angle = np.deg2rad(90.0)
    horizontal_rot = np.array(
        (
            (np.cos(angle), 0.0, np.sin(angle), 0.0),
            (0.0, 1.0, 0.0, 0.0),
            (-np.sin(angle), 0.0, np.cos(angle), 0.28),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=float,
    )
    tilt = np.deg2rad(35.0)
    tilted_box = np.array(
        (
            (np.cos(tilt), -np.sin(tilt), 0.0, 0.18),
            (np.sin(tilt), np.cos(tilt), 0.0, 0.02),
            (0.0, 0.0, 1.0, 0.24),
            (0.0, 0.0, 0.0, 1.0),
        ),
        dtype=float,
    )

    class MultiPrimitiveLink:
        def __init__(self):
            self.col_objects = [
                (arm_cylinder, horizontal_rot),
                (palm_box, tilted_box),
            ]

    class MultiPrimitiveRobot:
        links = [MultiPrimitiveLink()]

        def jac_geo(self, _q, _axis, mode="python"):
            assert mode == "python"
            return [np.zeros((6, 1))], [np.eye(4)]

    distances = evaluate_cylinder_obstacle_distances(
        MultiPrimitiveRobot(),
        [0.0],
        center_xy=[0.0, 0.0],
        radius=0.08,
        height=0.15,
        geometry_source="test",
    )

    # Cilindro horizontal (eixo X, raio 0.05) centrado em z=0.28:
    # a superficie mais proxima da mesa esta em z = 0.28 - 0.05 = 0.23
    # (esfera envolvente flutuaria 61.8 mm abaixo, em z = 0.1682).
    np.testing.assert_allclose(
        distances.first_witness_points[0][2], 0.23, atol=1e-9
    )
    assert primitive_surface_signed_distance(
        arm_cylinder, horizontal_rot, distances.first_witness_points[0]
    ) == pytest.approx(0.0, abs=1e-12)
    assert primitive_surface_signed_distance(
        palm_box, tilted_box, distances.first_witness_points[1]
    ) == pytest.approx(0.0, abs=1e-12)
    for idx in (0, 1):
        obs_sdf, _ = _signed_distance_and_gradient(
            distances.second_witness_points[idx],
            center_xy=np.array((0.0, 0.0)),
            radius=0.08,
            z_min=0.0,
            z_max=0.15,
        )
        assert obs_sdf == pytest.approx(0.0, abs=1e-12)
        phys_dist = float(
            np.linalg.norm(
                distances.first_witness_points[idx]
                - distances.second_witness_points[idx]
            )
        )
        assert phys_dist + 1e-9 >= distances.distances[idx]


def test_ur3e_rg2_all_primitives_table_witnesses_touch_exact_surfaces():
    uaibot = pytest.importorskip("uaibot")
    robot = uaibot.Robot.create_ur_ur3e()
    configure_ur3e_rg2_project_collision_model(robot, uaibot)

    for q in (
        (0.0, -1.57, 1.57, -1.57, -1.57, 0.0),
        (0.45, -1.20, 1.35, -1.72, -1.57, 0.50),
    ):
        distances = evaluate_cylinder_obstacle_distances(
            robot,
            q,
            center_xy=[0.35, 0.0],
            radius=0.08,
            height=0.15,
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
                obs_sdf, _ = _signed_distance_and_gradient(
                    distances.second_witness_points[idx],
                    center_xy=np.array((0.35, 0.0)),
                    radius=0.08,
                    z_min=0.0,
                    z_max=0.15,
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
                assert primitive_bounding_radius(primitive) > 0.0
                idx += 1
        assert idx == 19


def test_cylinder_signed_distance_uses_the_closest_cap_inside_the_table():
    distance, gradient = _signed_distance_and_gradient(
        np.array((0.02, 0.0, 0.145)),
        center_xy=np.array((0.0, 0.0)),
        radius=0.10,
        z_min=0.0,
        z_max=0.15,
    )

    assert distance == pytest.approx(-0.005)
    np.testing.assert_allclose(gradient, (0.0, 0.0, 1.0))


def test_cylinder_obstacle_inflates_the_table_caps_by_the_volume_radius():
    distances = evaluate_cylinder_obstacle_distances(
        RobotNearTableTop(),
        [0.0],
        center_xy=[0.0, 0.0],
        radius=0.08,
        height=0.15,
        geometry_source="test",
    )

    assert distances.distances[0] < 0.0
