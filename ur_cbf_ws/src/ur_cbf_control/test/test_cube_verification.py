import json
import unittest

from ur_cbf_control.cube_verification import (
    CubePoseSample,
    CubeVerificationConfig,
    CubeVerificationError,
    CubeVerificationTracker,
    evaluate_cube_verification,
)


def _base_config(**overrides) -> CubeVerificationConfig:
    params = dict(
        initial_cube_position_base=(0.35, 0.0, 0.17),
        cylinder_position_base_xy=(0.35, 0.0),
        drop_position_base_xy=(0.30, -0.18),
        cylinder_radius_m=0.08,
        cube_size_m=0.04,
        drop_box_size_m=(0.08, 0.08, 0.04),
        drop_box_center_z_m=0.02,
        drop_box_base_thickness_m=0.005,
        drop_box_wall_thickness_m=0.005,
        min_lift_elevation_m=0.010,
        transport_tcp_tolerance_m=0.030,
        drop_xy_tolerance_m=0.010,
        drop_z_tolerance_m=0.010,
        min_stable_duration_s=1.0,
        max_stable_displacement_m=0.002,
        require_live_pose_source=False,
    )
    params.update(overrides)
    return CubeVerificationConfig(**params)


def _nominal_samples(
    *,
    pose_source: str = "gazebo_pose",
    lift_peak_z: float = 0.184,
    transport_offset_m: float = 0.002,
    final_xy: tuple[float, float] = (0.302, -0.178),
    final_z: float = 0.025,
    include_drop_bounce: bool = True,
    post_release_duration_s: float = 2.0,
    trailing_drift_m: float = 0.0,
) -> list[CubePoseSample]:
    samples: list[CubePoseSample] = []
    # WP0: aproximacao (cubo parado na mesa).
    for i in range(5):
        t = i * 0.1
        samples.append(
            CubePoseSample(
                sim_time_s=t,
                waypoint_index=0,
                phase="approach",
                cube_position_base=(0.35, 0.0, 0.17),
                tcp_position_base=(0.35, 0.0, 0.30 - 0.03 * i),
                pose_source=pose_source,
            )
        )
    # WP1: transporte (eleva para lift_peak_z, sai da mesa, desce para release z=0.08).
    transport_pts = (
        (0.35, 0.0, 0.172),
        (0.34, -0.04, lift_peak_z),
        (0.32, -0.10, 0.14),
        (0.30, -0.18, 0.08),
    )
    for k, tcp in enumerate(transport_pts):
        t = 1.0 + k * 0.2
        cube = (tcp[0] + transport_offset_m, tcp[1], tcp[2])
        samples.append(
            CubePoseSample(
                sim_time_s=t,
                waypoint_index=1,
                phase="transport",
                cube_position_base=cube,
                tcp_position_base=tcp,
                pose_source=pose_source,
            )
        )
    # WP2: pos-liberacao (queda livre opcional + repouso estavel na caixa).
    t_rel = 2.0
    if include_drop_bounce:
        samples.append(
            CubePoseSample(
                sim_time_s=t_rel,
                waypoint_index=2,
                phase="post_release",
                cube_position_base=(final_xy[0], final_xy[1], 0.08),
                tcp_position_base=(0.30, -0.18, 0.12),
                pose_source=pose_source,
            )
        )
        samples.append(
            CubePoseSample(
                sim_time_s=t_rel + 0.1,
                waypoint_index=2,
                phase="post_release",
                cube_position_base=(final_xy[0], final_xy[1], 0.035),
                tcp_position_base=(0.25, -0.22, 0.18),
                pose_source=pose_source,
            )
        )
        t_settle = t_rel + 0.2
    else:
        t_settle = t_rel

    steps = max(2, int(round(post_release_duration_s / 0.1)) + 1)
    for j in range(steps):
        frac = j / max(1, steps - 1)
        t = t_settle + j * 0.1
        cx = final_xy[0] + trailing_drift_m * frac
        cy = final_xy[1]
        samples.append(
            CubePoseSample(
                sim_time_s=t,
                waypoint_index=2,
                phase="post_release",
                cube_position_base=(cx, cy, final_z),
                tcp_position_base=(0.0, -0.44, 0.30),
                pose_source=pose_source,
            )
        )
    return samples


class CubeVerificationTest(unittest.TestCase):
    def test_nominal_pick_transport_drop_with_gazebo_bounce_passes(self):
        cfg = _base_config(require_live_pose_source=True)
        result = evaluate_cube_verification(_nominal_samples(), cfg)
        self.assertTrue(result.passed)
        self.assertTrue(result.criteria["lifted_from_table"].passed)
        self.assertTrue(result.criteria["tracked_tcp_during_transport"].passed)
        self.assertTrue(result.criteria["released_in_drop_box"].passed)

        lift_m = result.criteria["lifted_from_table"].metrics
        self.assertAlmostEqual(lift_m["max_elevation_above_initial_mm"], 14.0, places=3)
        self.assertTrue(lift_m["left_table_horizontally"])

        track_m = result.criteria["tracked_tcp_during_transport"].metrics
        self.assertAlmostEqual(track_m["max_tcp_cube_distance_mm"], 2.0, places=3)

        drop_m = result.criteria["released_in_drop_box"].metrics
        self.assertLessEqual(drop_m["final_xy_error_mm"], 10.0)
        self.assertTrue(drop_m["contained_in_box"])
        self.assertTrue(drop_m["supported_on_box_base"])
        self.assertTrue(drop_m["stable_ok"])
        self.assertGreaterEqual(drop_m["stable_duration_s"], 1.0)

        # Estritamente serializavel em JSON sem NaN/inf.
        encoded = json.dumps(result.to_dict(), allow_nan=False)
        self.assertIn("lifted_from_table", encoded)

    def test_fails_when_cube_does_not_lift_sufficiently_from_table(self):
        cfg = _base_config()
        samples = _nominal_samples(lift_peak_z=0.174)  # apenas +4 mm < 10 mm
        result = evaluate_cube_verification(samples, cfg)
        self.assertFalse(result.passed)
        self.assertFalse(result.criteria["lifted_from_table"].passed)
        self.assertTrue(result.criteria["tracked_tcp_during_transport"].passed)
        self.assertTrue(result.criteria["released_in_drop_box"].passed)

    def test_fails_when_cube_slips_away_from_tcp_during_transport(self):
        cfg = _base_config()
        samples = _nominal_samples(transport_offset_m=0.055)  # 55 mm > 30 mm
        result = evaluate_cube_verification(samples, cfg)
        self.assertFalse(result.passed)
        self.assertFalse(result.criteria["tracked_tcp_during_transport"].passed)

    def test_fails_when_cube_lands_outside_xy_tolerance_or_unsupported(self):
        cfg = _base_config()
        # 14 mm fora do centro XY (> 10 mm).
        bad_xy = evaluate_cube_verification(
            _nominal_samples(final_xy=(0.314, -0.18)), cfg
        )
        self.assertFalse(bad_xy.passed)
        self.assertFalse(bad_xy.criteria["released_in_drop_box"].passed)
        self.assertFalse(
            bad_xy.criteria["released_in_drop_box"].metrics["xy_within_tolerance"]
        )

        # Cubo flutuando / apoiado na borda da caixa (z=0.055 vs 0.025).
        bad_z = evaluate_cube_verification(_nominal_samples(final_z=0.055), cfg)
        self.assertFalse(bad_z.passed)
        self.assertFalse(bad_z.criteria["released_in_drop_box"].passed)
        self.assertFalse(
            bad_z.criteria["released_in_drop_box"].metrics["supported_on_box_base"]
        )

    def test_fails_when_post_release_stability_duration_or_drift_fails(self):
        cfg = _base_config()
        # Duracao menor que 1.0 s.
        too_short = evaluate_cube_verification(
            _nominal_samples(post_release_duration_s=0.5), cfg
        )
        self.assertFalse(too_short.passed)
        self.assertFalse(too_short.criteria["released_in_drop_box"].metrics["stable_ok"])

        # Deriva continua de 8 mm ao longo de 2.0 s (> 2 mm por >= 1 s).
        drifting = evaluate_cube_verification(
            _nominal_samples(post_release_duration_s=2.0, trailing_drift_m=0.008),
            cfg,
        )
        self.assertFalse(drifting.passed)
        self.assertFalse(drifting.criteria["released_in_drop_box"].metrics["stable_ok"])

    def test_requires_live_pose_source_when_configured(self):
        cfg = _base_config(require_live_pose_source=True)
        fallback_samples = _nominal_samples(pose_source="static_fallback")
        result = evaluate_cube_verification(fallback_samples, cfg)
        self.assertFalse(result.passed)
        self.assertFalse(result.criteria["lifted_from_table"].passed)
        self.assertFalse(result.criteria["tracked_tcp_during_transport"].passed)
        self.assertFalse(result.criteria["released_in_drop_box"].passed)

    def test_tracker_fails_cleanly_when_only_approach_was_recorded(self):
        tracker = CubeVerificationTracker(_base_config())
        tracker.record(
            sim_time_s=0.0,
            waypoint_index=0,
            phase="approach",
            cube_position_base=(0.35, 0.0, 0.17),
            tcp_position_base=(0.0, -0.44, 0.69),
            pose_source="kinematic_headless",
        )
        res = tracker.evaluate()
        self.assertFalse(res.passed)
        self.assertEqual(res.transport_samples, 0)
        self.assertEqual(res.post_release_samples, 0)

    def test_rejects_invalid_config_values(self):
        with self.assertRaises(CubeVerificationError):
            _base_config(min_lift_elevation_m=-0.01)
        with self.assertRaises(CubeVerificationError):
            _base_config(drop_xy_tolerance_m=0.0)
        with self.assertRaises(CubeVerificationError):
            _base_config(min_stable_duration_s=0.0)


if __name__ == "__main__":
    unittest.main()
