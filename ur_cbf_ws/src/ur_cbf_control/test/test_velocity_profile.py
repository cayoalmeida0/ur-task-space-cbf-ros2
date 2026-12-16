import json
import math
from pathlib import Path
import unittest

import numpy as np

from ur_cbf_control.nominal_control import compute_position_control
from ur_cbf_control.velocity_profile import (
    VelocityProfileConfig,
    VelocityProfileError,
    resolve_symmetric_grasp_yaw,
    resolve_velocity_profile,
)


class VelocityProfileTest(unittest.TestCase):
    def test_defaults_preserve_current_behavior_for_all_profiles(self):
        for profile in ("simple", "complex", "challenging"):
            for task_type in ("cartesian", "manipulation"):
                resolved = resolve_velocity_profile(
                    VelocityProfileConfig(
                        trajectory_profile=profile,
                        task_type=task_type,
                    )
                )
                self.assertEqual(resolved.effective_position_gains, (1.0, 1.0, 1.0))
                self.assertFalse(resolved.challenging_gains_applied)
                self.assertEqual(resolved.final_position_tolerance, 0.001)
                self.assertEqual(resolved.intermediate_position_tolerance, 0.001)
                self.assertEqual(resolved.final_hold_duration, 0.5)
                self.assertEqual(resolved.intermediate_hold_duration, 0.5)
                self.assertEqual(resolved.settle_duration, 0.5)
                for idx in range(3):
                    self.assertEqual(resolved.tolerance_for_waypoint(idx, 3), 0.001)
                    self.assertEqual(
                        resolved.hold_abort_tolerance_for_waypoint(idx, 3),
                        0.002,
                    )
                    self.assertEqual(resolved.hold_duration_for_waypoint(idx, 3), 0.5)

    def test_challenging_position_gains_opt_in_only_applies_to_challenging_or_manipulation(
        self,
    ):
        simple_cartesian = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="simple",
                task_type="cartesian",
                position_gains=(1.0, 1.0, 1.0),
                challenging_position_gains=(3.0, 3.0, 3.0),
            )
        )
        self.assertEqual(simple_cartesian.effective_position_gains, (1.0, 1.0, 1.0))
        self.assertFalse(simple_cartesian.challenging_gains_applied)

        complex_cartesian = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="complex",
                task_type="cartesian",
                position_gains=(1.2, 1.2, 1.2),
                challenging_position_gains=(3.0, 3.0, 3.0),
            )
        )
        self.assertEqual(complex_cartesian.effective_position_gains, (1.2, 1.2, 1.2))
        self.assertFalse(complex_cartesian.challenging_gains_applied)

        challenging_cartesian = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="cartesian",
                position_gains=(1.0, 1.0, 1.0),
                challenging_position_gains=(3.0, 3.0, 3.0),
            )
        )
        self.assertEqual(
            challenging_cartesian.effective_position_gains,
            (3.0, 3.0, 3.0),
        )
        self.assertTrue(challenging_cartesian.challenging_gains_applied)

        simple_manipulation = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="simple",
                task_type="manipulation",
                position_gains=(1.0, 1.0, 1.0),
                challenging_position_gains=(2.5, 2.5, 3.5),
            )
        )
        self.assertEqual(
            simple_manipulation.effective_position_gains,
            (2.5, 2.5, 3.5),
        )
        self.assertTrue(simple_manipulation.challenging_gains_applied)

    def test_higher_gain_saturates_ceiling_earlier_without_exceeding_speed_limit(self):
        default_profile = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
            )
        )
        fast_profile = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                challenging_position_gains=(3.0, 3.0, 3.0),
            )
        )

        # Com erro de 4 cm (< 8 cm), Kp=1 nao satura (v=4 cm/s), mas Kp=3 satura em 8 cm/s.
        common = dict(
            error=(0.04, 0.0, 0.0),
            translational_jacobian=np.eye(3),
            model_joint_names=("j1", "j2", "j3"),
            controller_joint_names=("j1", "j2", "j3"),
            damping=0.05,
            max_cartesian_speed=default_profile.max_cartesian_speed,
            max_abs_joint_velocity=default_profile.max_abs_joint_velocity,
        )
        slow_cmd = compute_position_control(
            gains=default_profile.effective_position_gains,
            **common,
        )
        fast_cmd = compute_position_control(
            gains=fast_profile.effective_position_gains,
            **common,
        )
        self.assertFalse(slow_cmd.cartesian_saturated)
        self.assertAlmostEqual(slow_cmd.cartesian_velocity[0], 0.04)
        self.assertTrue(fast_cmd.cartesian_saturated)
        self.assertAlmostEqual(fast_cmd.cartesian_velocity[0], 0.08)

    def test_intermediate_tolerance_preserves_final_target_tolerance(self):
        resolved = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                position_tolerance=0.001,
                intermediate_waypoint_tolerance=0.005,
            )
        )
        # 3 waypoints: cubo (0), caixa (1), HOME (2 - final).
        self.assertAlmostEqual(resolved.tolerance_for_waypoint(0, 3), 0.005)
        self.assertAlmostEqual(resolved.tolerance_for_waypoint(1, 3), 0.005)
        self.assertAlmostEqual(resolved.tolerance_for_waypoint(2, 3), 0.001)
        self.assertAlmostEqual(
            resolved.hold_abort_tolerance_for_waypoint(0, 3), 0.010
        )
        self.assertAlmostEqual(
            resolved.hold_abort_tolerance_for_waypoint(2, 3), 0.002
        )

        # Trajetoria com 1 unico waypoint sempre mantem tolerancia final.
        self.assertAlmostEqual(resolved.tolerance_for_waypoint(0, 1), 0.001)

    def test_configurable_reduced_holds_including_zero_intermediate_hold(self):
        reduced = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                success_hold_duration=0.25,
                intermediate_hold_duration=0.10,
                settle_duration=0.20,
            )
        )
        self.assertAlmostEqual(reduced.hold_duration_for_waypoint(0, 3), 0.10)
        self.assertAlmostEqual(reduced.hold_duration_for_waypoint(1, 3), 0.10)
        self.assertAlmostEqual(reduced.hold_duration_for_waypoint(2, 3), 0.25)
        self.assertFalse(
            reduced.is_hold_completed(
                elapsed_simulated=0.05, waypoint_index=0, waypoint_count=3
            )
        )
        self.assertTrue(
            reduced.is_hold_completed(
                elapsed_simulated=0.10, waypoint_index=0, waypoint_count=3
            )
        )
        self.assertFalse(
            reduced.is_hold_completed(
                elapsed_simulated=0.20, waypoint_index=2, waypoint_count=3
            )
        )
        self.assertTrue(
            reduced.is_hold_completed(
                elapsed_simulated=0.25, waypoint_index=2, waypoint_count=3
            )
        )

        zero_inter = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="cartesian",
                success_hold_duration=0.5,
                intermediate_hold_duration=0.0,
            )
        )
        self.assertEqual(zero_inter.hold_duration_for_waypoint(0, 5), 0.0)
        self.assertTrue(
            zero_inter.is_hold_completed(
                elapsed_simulated=0.0, waypoint_index=0, waypoint_count=5
            )
        )
        self.assertEqual(zero_inter.hold_duration_for_waypoint(4, 5), 0.5)
        self.assertFalse(
            zero_inter.is_hold_completed(
                elapsed_simulated=0.0, waypoint_index=4, waypoint_count=5
            )
        )

    def test_record_is_strictly_json_serializable(self):
        resolved = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                challenging_position_gains=(3.0, 3.0, 3.0),
                intermediate_waypoint_tolerance=0.005,
                intermediate_hold_duration=0.15,
            )
        )
        record = resolved.to_record()
        encoded = json.dumps(record, allow_nan=False)
        decoded = json.loads(encoded)
        self.assertTrue(decoded["challenging_gains_applied"])
        self.assertEqual(decoded["effective_position_gains"], [3.0, 3.0, 3.0])
        self.assertEqual(decoded["effective_intermediate_tolerance"], 0.005)
        self.assertEqual(decoded["final_position_tolerance"], 0.001)
        self.assertEqual(decoded["effective_intermediate_hold_duration"], 0.15)
        self.assertEqual(decoded["final_hold_duration"], 0.5)

    def test_rejects_invalid_configurations(self):
        # Ganho misto zero e positivo.
        with self.assertRaisesRegex(VelocityProfileError, "challenging_position_gains"):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    challenging_position_gains=(0.0, 2.0, 2.0),
                )
            )

        # Ganho negativo ou nao finito.
        with self.assertRaisesRegex(VelocityProfileError, "challenging_position_gains"):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    challenging_position_gains=(-1.0, -1.0, -1.0),
                )
            )
        with self.assertRaisesRegex(VelocityProfileError, "finitos"):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    challenging_position_gains=(math.nan, 1.0, 1.0),
                )
            )

        # Tolerancia intermediaria menor que a tolerancia final.
        with self.assertRaisesRegex(
            VelocityProfileError,
            "intermediate_waypoint_tolerance",
        ):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    position_tolerance=0.002,
                    intermediate_waypoint_tolerance=0.001,
                )
            )

        # Hold intermediario negativo diferente da sentinela -1.0.
        with self.assertRaisesRegex(
            VelocityProfileError,
            "intermediate_hold_duration",
        ):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    intermediate_hold_duration=-0.25,
                )
            )

        # Indice de waypoint invalido.
        resolved = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="simple",
                task_type="cartesian",
            )
        )
        with self.assertRaises(VelocityProfileError):
            resolved.tolerance_for_waypoint(1, 1)
        with self.assertRaises(VelocityProfileError):
            resolved.hold_duration_for_waypoint(-1, 3)

    def test_yaml_defaults_remain_behavior_preserving(self):
        yaml_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "cartesian_position.yaml"
        )
        content = yaml_path.read_text(encoding="utf-8")
        self.assertIn("position_gains: [1.0, 1.0, 1.0]", content)
        self.assertIn("challenging_position_gains: [0.0, 0.0, 0.0]", content)
        self.assertIn("orientation_gains: [0.5, 0.5, 0.5]", content)
        self.assertIn("challenging_orientation_gains: [0.0, 0.0, 0.0]", content)
        self.assertIn("couple_orientation_gains_to_position: false", content)
        self.assertIn("max_angular_speed: 0.0", content)
        self.assertIn("orientation_error_mode: vee", content)
        self.assertIn("manipulation_home_orientation_mode: target", content)
        self.assertIn("position_tolerance: 0.001", content)
        self.assertIn("intermediate_waypoint_tolerance: 0.0", content)
        self.assertIn("settle_duration: 0.5", content)
        self.assertIn("success_hold_duration: 0.5", content)
        self.assertIn("intermediate_hold_duration: -1.0", content)

    def test_orientation_gain_coupling_and_explicit_override_are_opt_in(self):
        default_resolved = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                challenging_position_gains=(3.0, 3.0, 3.0),
            )
        )
        self.assertEqual(default_resolved.effective_orientation_gains, (0.5, 0.5, 0.5))
        self.assertFalse(default_resolved.orientation_gains_coupled)
        self.assertIsNone(default_resolved.effective_max_angular_speed)
        self.assertEqual(default_resolved.manipulation_home_orientation_mode, "target")

        coupled = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                position_gains=(1.0, 1.0, 1.0),
                challenging_position_gains=(3.0, 3.0, 3.0),
                orientation_gains=(0.5, 0.5, 0.5),
                couple_orientation_gains_to_position=True,
            )
        )
        self.assertEqual(coupled.effective_orientation_gains, (1.5, 1.5, 1.5))
        self.assertTrue(coupled.orientation_gains_coupled)
        self.assertFalse(coupled.challenging_orientation_gains_applied)

        explicit_ori = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
                challenging_position_gains=(3.0, 3.0, 3.0),
                challenging_orientation_gains=(1.2, 1.2, 1.2),
                couple_orientation_gains_to_position=True,
                max_angular_speed=0.25,
                manipulation_home_orientation_mode="position_only",
            )
        )
        self.assertEqual(explicit_ori.effective_orientation_gains, (1.2, 1.2, 1.2))
        self.assertTrue(explicit_ori.challenging_orientation_gains_applied)
        self.assertFalse(explicit_ori.orientation_gains_coupled)
        self.assertAlmostEqual(explicit_ori.effective_max_angular_speed, 0.25)
        self.assertEqual(
            explicit_ori.manipulation_home_orientation_mode,
            "position_only",
        )

    def test_rejects_invalid_angular_speed_and_home_orientation_mode(self):
        with self.assertRaisesRegex(VelocityProfileError, "max_angular_speed"):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    max_angular_speed=-0.1,
                )
            )
        with self.assertRaisesRegex(
            VelocityProfileError, "manipulation_home_orientation_mode"
        ):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    manipulation_home_orientation_mode="invalid",
                )
            )
        with self.assertRaisesRegex(
            VelocityProfileError, "orientation_error_mode"
        ):
            resolve_velocity_profile(
                VelocityProfileConfig(
                    trajectory_profile="challenging",
                    task_type="manipulation",
                    orientation_error_mode="invalid",
                )
            )

    def test_grasp_yaw_symmetry_pi_avoids_antipodal_fold_opt_in(self):
        # Pose inicial real da RG2 em q=[0,-1.57,0,-1.57,0,0] (x=+Z, y=-X, z=-Y):
        # R0 = [[0,-1,0],[0,0,-1],[1,0,0]] -> yaw=+pi/2 e antipodal (180 deg), yaw=-pi/2 e 90 deg.
        r0 = (
            (0.0, -1.0, 0.0),
            (0.0, 0.0, -1.0),
            (1.0, 0.0, 0.0),
        )
        # Padrao (symmetry_pi=False) preserva o yaw exato solicitado.
        yaw_off, flipped_off = resolve_symmetric_grasp_yaw(
            r0, math.pi / 2.0, symmetry_pi=False
        )
        self.assertAlmostEqual(yaw_off, math.pi / 2.0)
        self.assertFalse(flipped_off)

        # Opt-in (symmetry_pi=True) escolhe -pi/2 em vez de +pi/2 (90 deg vs 180 deg).
        yaw_on, flipped_on = resolve_symmetric_grasp_yaw(
            r0, math.pi / 2.0, symmetry_pi=True
        )
        self.assertAlmostEqual(yaw_on, -math.pi / 2.0)
        self.assertTrue(flipped_on)

        # Para yaw=0.0, +0 e pi tem distancias quase iguais (~120 deg); histerese preserva 0.0.
        yaw_zero, flipped_zero = resolve_symmetric_grasp_yaw(
            r0, 0.0, symmetry_pi=True
        )
        self.assertAlmostEqual(yaw_zero, 0.0)
        self.assertFalse(flipped_zero)

        # Para yaw=-pi/2, ja esta no ramo curto (90 deg); nao inverte.
        yaw_neg, flipped_neg = resolve_symmetric_grasp_yaw(
            r0, -math.pi / 2.0, symmetry_pi=True
        )
        self.assertAlmostEqual(yaw_neg, -math.pi / 2.0)
        self.assertFalse(flipped_neg)

        # Configuracao padrao mantem grasp_yaw_symmetry_pi=False.
        resolved_default = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile="challenging",
                task_type="manipulation",
            )
        )
        self.assertFalse(resolved_default.grasp_yaw_symmetry_pi)
        self.assertFalse(resolved_default.to_record()["grasp_yaw_symmetry_pi"])


if __name__ == "__main__":
    unittest.main()
