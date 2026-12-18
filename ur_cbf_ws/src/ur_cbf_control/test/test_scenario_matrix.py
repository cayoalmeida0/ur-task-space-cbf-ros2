import io
import json
import math
import unittest
from contextlib import redirect_stderr, redirect_stdout

from ur_cbf_control.scenario_matrix import (
    DEFAULT_UR3E_RG2_HOME_BASE,
    ManipulationScenario,
    ScenarioReachabilityError,
    ScenarioValidationError,
    ScenarioValidationLimits,
    build_extreme_cbf_scenarios,
    build_manipulation_scenario,
    build_validated_robust_scenarios,
    evaluate_scenario_reachability,
    generate_scenario_matrix,
    get_vertical_reach_geometry,
    main as scenario_matrix_main,
    select_scenario,
    validate_manipulation_scenario,
)


class ScenarioMatrixTest(unittest.TestCase):
    def test_default_matrix_is_deterministic_and_covers_all_dimensions(self):
        first = generate_scenario_matrix()
        second = generate_scenario_matrix()
        self.assertEqual(first, second)
        self.assertGreater(len(first), 20)

        ids = [scenario.scenario_id for scenario in first]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(
            [scenario.index for scenario in first],
            list(range(len(first))),
        )

        grid = [s for s in first if s.category == "grid"]
        edges = [s for s in first if s.category == "workspace_edge"]
        self.assertEqual(len(grid), 4 * 3 * 2 * 2)
        self.assertGreaterEqual(len(edges), 4)

        self.assertGreater(len({s.cube_position[:2] for s in grid}), 1)
        self.assertGreater(len({s.cylinder_height for s in grid}), 1)
        self.assertGreater(len({s.manipulation_grasp_yaw for s in grid}), 1)
        self.assertGreater(len({s.drop_position for s in grid}), 1)

        # Todos os cenarios gerados devem passar na validacao padrao.
        for scenario in first:
            validate_manipulation_scenario(scenario)

    def test_launch_arguments_match_existing_manipulation_launcher_schema(self):
        scenario = select_scenario(0)
        args = scenario.to_control_launch_arguments()

        expected_keys = {
            "execute_test",
            "task_type",
            "trajectory_profile",
            "task_control_mode",
            "orientation_target_mode",
            "manipulation_grasp_yaw",
            "manipulation_home_mode",
            "manipulation_home_height",
            "manipulation_object_frame",
            "cube_position",
            "drop_position",
            "cylinder_position",
            "cylinder_radius",
            "cylinder_height",
            "cylinder_safe_distance",
            "cube_size",
            "cube_cbf_mode",
            "cube_safe_distance",
            "cube_cbf_gain",
            "cube_cbf_contact_activation_distance",
            "cube_cbf_excluded_pairs",
            "cube_witness_mode",
            "self_collision_cbf_mode",
            "workspace_cbf_mode",
            "cylinder_cbf_mode",
            "experiment_id",
        }
        self.assertTrue(expected_keys.issubset(args.keys()))
        self.assertEqual(args["execute_test"], "true")
        self.assertEqual(args["task_type"], "manipulation")
        self.assertEqual(args["trajectory_profile"], "challenging")
        self.assertEqual(args["task_control_mode"], "pose")
        self.assertEqual(args["orientation_target_mode"], "vertical_yaw")
        self.assertEqual(args["self_collision_cbf_mode"], "enforce")
        self.assertEqual(args["workspace_cbf_mode"], "enforce")
        self.assertEqual(args["cylinder_cbf_mode"], "enforce")
        self.assertEqual(args["cube_cbf_mode"], "enforce")
        self.assertEqual(args["cube_cbf_contact_activation_distance"], "0.03")
        self.assertEqual(args["experiment_id"], scenario.scenario_id)

        sim_args = scenario.to_simulation_launch_arguments()
        self.assertEqual(sim_args["table_height"], args["cylinder_height"])
        self.assertEqual(sim_args["cube_size"], args["cube_size"])

    def test_select_scenario_supports_index_string_index_and_id(self):
        matrix = generate_scenario_matrix()
        target = matrix[5]
        self.assertEqual(select_scenario(5, matrix), target)
        self.assertEqual(select_scenario("5", matrix), target)
        self.assertEqual(select_scenario(target.scenario_id, matrix), target)

        with self.assertRaisesRegex(ScenarioValidationError, "fora da faixa"):
            select_scenario(-1, matrix)
        with self.assertRaisesRegex(ScenarioValidationError, "fora da faixa"):
            select_scenario(len(matrix), matrix)
        with self.assertRaisesRegex(ScenarioValidationError, "desconhecido"):
            select_scenario("inexistente_999", matrix)

    def test_rejects_cube_outside_workspace_bounds_or_margin(self):
        # workspace x=[-0.45, 0.45], margin=0.05 -> efetivo [-0.40, 0.40]
        with self.assertRaisesRegex(ScenarioValidationError, "Cubo fora do workspace"):
            build_manipulation_scenario(
                index=0,
                scenario_id="invalid_cube_x_margin",
                category="test",
                cube_xy=(-0.41, 0.0),
                cylinder_height=0.15,
                grasp_yaw=0.0,
                drop_xy=(0.20, 0.20),
            )

    def test_validates_asymmetric_workspace_with_base_link_sign_flip(self):
        # Em base_link, x_scene=-0.30 corresponde a x_base=+0.30.
        asymmetric_limits = ScenarioValidationLimits(
            workspace_bounds=(-0.20, 0.45, -0.55, 0.55, 0.02, 0.90),
            workspace_safe_margin=0.05,
            object_frame="base_link",
        )
        # x_scene=-0.30 -> x_base=+0.30 esta dentro de [-0.15, +0.40].
        valid = build_manipulation_scenario(
            index=0,
            scenario_id="asym_valid",
            category="test",
            cube_xy=(-0.30, 0.0),
            cylinder_height=0.15,
            grasp_yaw=0.0,
            drop_xy=(-0.20, 0.25),
            limits=asymmetric_limits,
        )
        self.assertEqual(valid.cube_position[0], -0.30)

        # x_scene=+0.30 -> x_base=-0.30 viola x_min + margin = -0.15!
        with self.assertRaisesRegex(ScenarioValidationError, "Cubo fora do workspace"):
            build_manipulation_scenario(
                index=1,
                scenario_id="asym_invalid",
                category="test",
                cube_xy=(0.30, 0.0),
                cylinder_height=0.15,
                grasp_yaw=0.0,
                drop_xy=(-0.20, 0.25),
                limits=asymmetric_limits,
            )

    def test_rejects_unreachable_drop_and_overlapping_drop(self):
        # Deposito dentro do retangulo workspace, mas fora do alcance radial (r=0.566 > 0.45).
        with self.assertRaisesRegex(ScenarioValidationError, "alcance radial"):
            build_manipulation_scenario(
                index=0,
                scenario_id="invalid_drop_reach",
                category="test",
                cube_xy=(-0.35, 0.0),
                cylinder_height=0.15,
                grasp_yaw=0.0,
                drop_xy=(0.35, 0.45),
            )

        # Deposito perto demais da base (r=0.05 < 0.18).
        with self.assertRaisesRegex(ScenarioValidationError, "alcance radial"):
            build_manipulation_scenario(
                index=1,
                scenario_id="invalid_drop_inner",
                category="test",
                cube_xy=(-0.35, 0.0),
                cylinder_height=0.15,
                grasp_yaw=0.0,
                drop_xy=(0.03, 0.04),
            )

        # Deposito sobreposto ao cilindro da mesa.
        with self.assertRaisesRegex(ScenarioValidationError, "muito proximo do cilindro"):
            build_manipulation_scenario(
                index=2,
                scenario_id="invalid_drop_overlap",
                category="test",
                cube_xy=(-0.35, 0.0),
                cylinder_height=0.15,
                grasp_yaw=0.0,
                drop_xy=(-0.30, 0.05),
            )

    def test_rejects_incoherent_heights_and_cube_off_table(self):
        base = select_scenario(0)

        bad_cube_z = ManipulationScenario(
            **{
                **base.__dict__,
                "cube_position": (
                    base.cube_position[0],
                    base.cube_position[1],
                    base.cylinder_height + 0.08,
                ),
            }
        )
        with self.assertRaisesRegex(ScenarioValidationError, "Altura do cubo incoerente"):
            validate_manipulation_scenario(bad_cube_z)

        bad_release = ManipulationScenario(
            **{**base.__dict__, "manipulation_release_height": 0.04}
        )
        with self.assertRaisesRegex(ScenarioValidationError, "Altura de soltura incoerente"):
            validate_manipulation_scenario(bad_release)

        bad_home = ManipulationScenario(
            **{**base.__dict__, "manipulation_home_height": 0.10}
        )
        with self.assertRaisesRegex(ScenarioValidationError, "Altura HOME"):
            validate_manipulation_scenario(bad_home)

        cube_off_cylinder = ManipulationScenario(
            **{
                **base.__dict__,
                "cylinder_position": (
                    base.cube_position[0] + 0.12,
                    base.cube_position[1],
                ),
            }
        )
        with self.assertRaisesRegex(ScenarioValidationError, "deslocado demais"):
            validate_manipulation_scenario(cube_off_cylinder)

    def test_generate_matrix_rejects_invalid_custom_combination_immediately(self):
        with self.assertRaisesRegex(ScenarioValidationError, "Altura do cilindro"):
            generate_scenario_matrix(
                cube_xy_positions=((-0.35, 0.0),),
                cylinder_heights=(0.40,),
                grasp_yaws=(0.0,),
                drop_positions=((-0.30, 0.20),),
                include_workspace_edge_cases=False,
            )

    def test_supports_model_agnostic_custom_limits(self):
        larger_robot_limits = ScenarioValidationLimits(
            workspace_bounds=(-0.75, 0.75, -0.75, 0.75, 0.02, 1.10),
            workspace_safe_margin=0.05,
            min_radial_distance=0.22,
            max_radial_distance=0.70,
            max_table_height=0.35,
            manipulation_home_height=0.45,
        )
        matrix = generate_scenario_matrix(
            cube_xy_positions=((-0.60, 0.10),),
            cylinder_heights=(0.30,),
            grasp_yaws=(0.0, math.pi / 2.0),
            drop_positions=((0.55, -0.25),),
            include_workspace_edge_cases=False,
            limits=larger_robot_limits,
            id_prefix="ur5e_matrix",
        )
        self.assertEqual(len(matrix), 2)
        self.assertTrue(matrix[0].scenario_id.startswith("ur5e_matrix_000"))

    def test_cli_lists_and_exports_valid_json(self):
        stdout = io.StringIO()
        with redirect_stdout(stdout):
            exit_code = scenario_matrix_main(["--scenario", "0", "--format", "json"])
        self.assertEqual(exit_code, 0)
        parsed = json.loads(stdout.getvalue())
        self.assertEqual(parsed["index"], 0)
        self.assertEqual(
            parsed["control_launch_arguments"]["trajectory_profile"],
            "challenging",
        )

        stderr = io.StringIO()
        with redirect_stderr(stderr):
            bad_code = scenario_matrix_main(["--scenario", "does_not_exist"])
        self.assertEqual(bad_code, 2)
        self.assertIn("Erro:", stderr.getvalue())

    def test_vertical_reachability_separates_unreachable_geometry_from_feasible(self):
        geom = get_vertical_reach_geometry("ur3e", "rg2", min_reach_margin_m=0.010)
        limits = ScenarioValidationLimits(
            vertical_reach_geometry=geom,
            home_position_base=DEFAULT_UR3E_RG2_HOME_BASE,
            home_orientation_mode="position_only",
        )
        # Cenario 01 (h=0.15) e alcancavel com folga > 50 mm.
        feasible = build_manipulation_scenario(
            index=0,
            scenario_id="reach_ok",
            category="test",
            cube_xy=(-0.35, 0.0),
            cylinder_height=0.15,
            grasp_yaw=0.0,
            drop_xy=(-0.30, 0.18),
            limits=limits,
        )
        rep_ok = evaluate_scenario_reachability(
            feasible,
            geometry=geom,
            home_position_base=DEFAULT_UR3E_RG2_HOME_BASE,
            home_orientation_mode="position_only",
        )
        self.assertTrue(rep_ok.feasible)
        self.assertGreater(rep_ok.cube_vertical_clearance_m, 0.04)

        # HOME vertical (home_orientation_mode="target") e fisicamente inalcancavel no UR3e+RG2.
        rep_home_vert = evaluate_scenario_reachability(
            feasible,
            geometry=geom,
            home_position_base=DEFAULT_UR3E_RG2_HOME_BASE,
            home_orientation_mode="target",
        )
        self.assertFalse(rep_home_vert.feasible)
        self.assertLess(rep_home_vert.home_clearance_m, -0.09)

        # Mesa alta (h=0.25) em (-0.18, 0.26) excede o alcance vertical (ScenarioReachabilityError).
        with self.assertRaises(ScenarioReachabilityError):
            build_manipulation_scenario(
                index=1,
                scenario_id="reach_fail_high_table",
                category="test",
                cube_xy=(-0.18, 0.26),
                cylinder_height=0.25,
                grasp_yaw=0.0,
                drop_xy=(0.16, -0.27),
                limits=limits,
            )

    def test_curated_robust_and_extreme_suites_are_well_formed(self):
        robust = build_validated_robust_scenarios()
        self.assertEqual(len(robust), 10)
        self.assertEqual(len({s.scenario_id for s in robust}), 10)
        # Variedade de quadrantes, alturas, yaws e depositos.
        self.assertGreaterEqual(len({s.cylinder_height for s in robust}), 4)
        self.assertGreaterEqual(len({round(s.manipulation_grasp_yaw, 4) for s in robust}), 3)
        self.assertGreaterEqual(len({s.drop_position for s in robust}), 5)

        extremes = build_extreme_cbf_scenarios()
        self.assertGreaterEqual(len(extremes), 2)
        for item in extremes:
            self.assertTrue(item.expected_failure_mode)
            self.assertTrue(item.expected_active_cbf)
            self.assertTrue(item.rationale)


if __name__ == "__main__":
    unittest.main()
