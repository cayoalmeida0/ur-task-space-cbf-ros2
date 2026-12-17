"""Ensaio protegido de regulacao cartesiana nominal de posicao."""

import ast
from enum import Enum, auto
import math
import os
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import MarkerArray

from ur_cbf_control.experiment import ControlTiming
from ur_cbf_control.experiment import evaluate_control_timing
from ur_cbf_control.experiment import ExperimentDataError
from ur_cbf_control.experiment import write_experiment_record
from ur_cbf_control.kinematics import KinematicState
from ur_cbf_control.kinematics import KinematicsError
from ur_cbf_control.kinematics import UaibotKinematics
from ur_cbf_control.kinematics import homogeneous_transform_from_xyz_rpy
from ur_cbf_control.manipulability import evaluate_manipulability
from ur_cbf_control.nominal_control import compute_position_control
from ur_cbf_control.nominal_control import NominalControlError
from ur_cbf_control.nominal_control import reorder_vector
from ur_cbf_control.nominal_control import rotation_error
from ur_cbf_control.nominal_control import rotation_error_log
from ur_cbf_control.qp_control import BoxConstrainedQpSolver
from ur_cbf_control.qp_control import compute_qp_position_control
from ur_cbf_control.qp_control import QpControlError
from ur_cbf_control.qp_control import QpDiagnostics
from ur_cbf_control.safety import JointStateValidationError
from ur_cbf_control.safety import OrderedJointState
from ur_cbf_control.safety import is_state_stale
from ur_cbf_control.safety import reorder_joint_state
from ur_cbf_control.safety import zero_velocity_command
from ur_cbf_control.self_collision_cbf import formulate_self_collision_cbf
from ur_cbf_control.self_collision_cbf import SelfCollisionCbfConstraints
from ur_cbf_control.self_collision_cbf import SelfCollisionCbfError
from ur_cbf_control.task_frames import get_task_frame_spec
from ur_cbf_control.trajectory import resolve_trajectory_waypoints
from ur_cbf_control.velocity_profile import VelocityProfileConfig
from ur_cbf_control.velocity_profile import resolve_symmetric_grasp_yaw
from ur_cbf_control.velocity_profile import resolve_velocity_profile
from ur_cbf_control.collision_spheres import evaluate_robot_collision_spheres
from ur_cbf_control.workspace_boundary import WorkspaceBoundaryCbfConstraints
from ur_cbf_control.workspace_boundary import WorkspaceBoundaryWitness
from ur_cbf_control.workspace_boundary import WorkspaceBoundaryCbfError
from ur_cbf_control.workspace_boundary import build_workspace_boundary_marker_array
from ur_cbf_control.workspace_boundary import closest_workspace_boundary_witness
from ur_cbf_control.workspace_boundary import formulate_workspace_boundary_cbf
from ur_cbf_control.witness_visualization import build_single_witness_marker_array
from ur_cbf_control.witness_visualization import build_clear_marker_array
from ur_cbf_control.witness_visualization import build_witness_marker_array
from ur_cbf_control.witness_visualization import WITNESS_VISUALIZATION_MODES
from ur_cbf_control.cylinder_obstacle_cbf import (
    CylinderObstacleCbfConstraints,
    CylinderObstacleCbfError,
    formulate_cylinder_obstacle_cbf,
)
from ur_cbf_control.box_obstacle_cbf import (
    BoxObstacleCbfConstraints,
    BoxObstacleCbfError,
    formulate_box_obstacle_cbf,
)
from ur_cbf_control.cube_verification import (
    CubeVerificationConfig,
    CubeVerificationResult,
    CubeVerificationTracker,
)
from ur_cbf_control.obstacle_visualization import (
    build_box_obstacle_marker_array,
    build_cylinder_obstacle_marker_array,
)
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    DEFAULT_UAIBOT_DISTANCE_EPS,
    DEFAULT_UAIBOT_DISTANCE_H,
    DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS,
    DEFAULT_UAIBOT_DISTANCE_MODE,
    DEFAULT_UAIBOT_DISTANCE_TOLERANCE,
    UAIBOT_DISTANCE_MODES,
    UaibotDistanceBackendError,
    UaibotDistanceConfig,
    resolve_distance_backend,
)


class Phase(Enum):
    WAITING = auto()
    SETTLING = auto()
    CONTROLLING = auto()
    HOLDING = auto()
    STOPPING = auto()


class CartesianPositionTest(Node):
    """Regula a posicao do efetuador e garante parada em qualquer falha."""

    def __init__(self) -> None:
        super().__init__("cartesian_position_test")
        self.declare_parameter("execute_test", False)
        self.declare_parameter("controller_node", "/forward_velocity_controller")
        self.declare_parameter(
            "command_topic",
            "/forward_velocity_controller/commands",
        )
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("required_simulation_node", "/gz_ros_control")
        self.declare_parameter("ur_type", "ur3e")
        self.declare_parameter(
            "model_joint_names",
            Parameter.Type.STRING_ARRAY,
        )
        self.declare_parameter("uaibot_mode", "auto")
        self.declare_parameter("onrobot_type", "rg2")
        self.declare_parameter("task_type", "cartesian")
        self.declare_parameter("trajectory_profile", "simple")
        self.declare_parameter("target_offset", [0.0, 0.0, 0.01])
        self.declare_parameter("position_gains", [1.0, 1.0, 1.0])
        self.declare_parameter("challenging_position_gains", [0.0, 0.0, 0.0])
        self.declare_parameter("task_control_mode", "pose")
        self.declare_parameter("orientation_gains", [0.5, 0.5, 0.5])
        self.declare_parameter("challenging_orientation_gains", [0.0, 0.0, 0.0])
        self.declare_parameter("couple_orientation_gains_to_position", False)
        self.declare_parameter("max_angular_speed", 0.0)
        self.declare_parameter("orientation_error_mode", "vee")
        self.declare_parameter("grasp_yaw_symmetry_pi", False)
        self.declare_parameter("orientation_target_mode", "initial")
        self.declare_parameter("target_orientation_rpy", [0.0, 0.0, 0.0])
        # Objetos da cena Gazebo sao descritos em base_link por padrao. O
        # controlador/UAIbot trabalha no frame DH base, rotacionado pi em Z.
        self.declare_parameter("manipulation_object_frame", "base_link")
        self.declare_parameter("cube_position", [-0.35, 0.0, 0.17])
        self.declare_parameter(
            "cube_pose_topic", "/model/manipulation_cube/pose"
        )
        self.declare_parameter("cube_pose_timeout", 0.25)
        self.declare_parameter("drop_position", [-0.15, 0.0])
        self.declare_parameter("cylinder_position", [-0.35, 0.0])
        self.declare_parameter("cylinder_radius", 0.08)
        self.declare_parameter("cylinder_height", 0.15)
        self.declare_parameter("cube_size", 0.04)
        self.declare_parameter("drop_box_size", [0.08, 0.08, 0.04])
        self.declare_parameter("drop_box_center_z", 0.02)
        self.declare_parameter("drop_box_safe_distance", 0.005)
        # Mantidos para compatibilidade com ensaios antigos. A tarefa de
        # manipulacao atual usa somente cubo, caixa e HOME, sem aproximacao,
        # elevacao ou retracao explicitas.
        self.declare_parameter("manipulation_approach_height", 0.05)
        self.declare_parameter("manipulation_lift_height", 0.05)
        self.declare_parameter("manipulation_drop_approach_height", 0.14)
        self.declare_parameter("manipulation_release_height", 0.08)
        self.declare_parameter("manipulation_retract_height", 0.16)
        self.declare_parameter("manipulation_home_mode", "initial")
        self.declare_parameter("manipulation_home_position", [0.0, 0.0, 0.30])
        self.declare_parameter("manipulation_home_height", 0.30)
        self.declare_parameter("manipulation_home_orientation_mode", "target")
        self.declare_parameter("manipulation_grasp_yaw", 0.0)
        self.declare_parameter("gripper_open_width", 0.08)
        self.declare_parameter("gripper_grasp_width", 0.035)
        self.declare_parameter(
            "gripper_width_topic", "/finger_width_controller/commands"
        )
        self.declare_parameter("damping", 0.05)
        self.declare_parameter("controller_mode", "qp")
        self.declare_parameter("qp_absolute_tolerance", 1e-6)
        self.declare_parameter("qp_relative_tolerance", 1e-6)
        self.declare_parameter("qp_max_iterations", 4000)
        self.declare_parameter("qp_time_limit", 0.01)
        self.declare_parameter("qp_polishing", False)
        self.declare_parameter("self_collision_cbf_mode", "off")
        self.declare_parameter("self_collision_safe_distance", 0.03)
        self.declare_parameter("self_collision_cbf_gain", 5.0)
        self.declare_parameter("self_collision_distance_tolerance", 5e-4)
        self.declare_parameter("self_collision_distance_max_iterations", 20)
        self.declare_parameter(
            "self_collision_excluded_pairs",
            Parameter.Type.STRING_ARRAY,
        )
        self.declare_parameter("self_collision_witness_mode", "closest")
        self.declare_parameter(
            "self_collision_witness_topic",
            "/self_collision/witness_markers",
        )
        self.declare_parameter("self_collision_witness_frame", "base")
        self.declare_parameter("workspace_cbf_mode", "monitor")
        self.declare_parameter(
            "workspace_bounds",
            [-0.45, 0.45, -0.55, 0.55, 0.05, 0.90],
        )
        self.declare_parameter("workspace_safe_margin", 0.05)
        self.declare_parameter("workspace_cbf_gain", 7.0)
        self.declare_parameter(
            "workspace_boundary_topic", "/workspace/boundary_markers"
        )
        self.declare_parameter("workspace_boundary_frame", "base")
        self.declare_parameter("workspace_boundary_line_width", 0.005)
        self.declare_parameter(
            "workspace_boundary_witness_topic",
            "/workspace/boundary_witness_markers",
        )
        self.declare_parameter("cylinder_cbf_mode", "off")
        self.declare_parameter("cylinder_safe_distance", 0.03)
        self.declare_parameter("cylinder_cbf_gain", 5.0)
        self.declare_parameter("cylinder_witness_mode", "closest")
        self.declare_parameter(
            "cylinder_witness_topic", "/cylinder_collision/witness_markers"
        )
        self.declare_parameter(
            "cylinder_obstacle_topic", "/table_collision/obstacle_marker"
        )
        self.declare_parameter("cylinder_obstacle_frame", "base")
        self.declare_parameter("cube_cbf_mode", "off")
        self.declare_parameter("cube_safe_distance", 0.005)
        self.declare_parameter("cube_cbf_gain", 5.0)
        self.declare_parameter("cube_cbf_contact_activation_distance", 0.06)
        self.declare_parameter(
            "cube_cbf_excluded_pairs",
            [
                "link_5_obj_4",
                "link_5_obj_5",
                "link_5_obj_6",
                "link_5_obj_7",
            ],
        )
        self.declare_parameter("cube_witness_mode", "closest")
        self.declare_parameter(
            "cube_witness_topic", "/cube_collision/witness_markers"
        )
        self.declare_parameter(
            "cube_obstacle_topic", "/cube_collision/obstacle_marker"
        )
        self.declare_parameter("cube_obstacle_frame", "base")
        self.declare_parameter(
            "drop_box_obstacle_topic", "/drop_box/obstacle_marker"
        )
        self.declare_parameter("drop_box_obstacle_frame", "base")
        self.declare_parameter("drop_box_witness_mode", "closest")
        self.declare_parameter(
            "drop_box_witness_topic", "/drop_box/witness_markers"
        )
        self.declare_parameter("distance_backend", DEFAULT_DISTANCE_BACKEND)
        self.declare_parameter("cylinder_distance_backend", "")
        self.declare_parameter("cube_distance_backend", "")
        self.declare_parameter("drop_box_distance_backend", "")
        self.declare_parameter("self_collision_distance_mode", "python")
        self.declare_parameter(
            "uaibot_distance_mode", DEFAULT_UAIBOT_DISTANCE_MODE
        )
        self.declare_parameter("uaibot_distance_h", DEFAULT_UAIBOT_DISTANCE_H)
        self.declare_parameter(
            "uaibot_distance_eps", DEFAULT_UAIBOT_DISTANCE_EPS
        )
        self.declare_parameter(
            "uaibot_distance_tolerance", DEFAULT_UAIBOT_DISTANCE_TOLERANCE
        )
        self.declare_parameter(
            "uaibot_distance_max_iterations",
            DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS,
        )
        self.declare_parameter("require_cube_verification", False)
        self.declare_parameter("cube_verification_min_lift_elevation", 0.010)
        self.declare_parameter(
            "cube_verification_transport_tcp_tolerance", 0.030
        )
        self.declare_parameter("cube_verification_drop_xy_tolerance", 0.010)
        self.declare_parameter("cube_verification_drop_z_tolerance", 0.010)
        self.declare_parameter("cube_verification_min_stable_duration", 1.0)
        self.declare_parameter(
            "cube_verification_max_stable_displacement", 0.002
        )
        self.declare_parameter("cube_verification_require_live_pose", True)
        self.declare_parameter("max_cartesian_speed", 0.01)
        self.declare_parameter("max_abs_joint_velocity", 0.10)
        self.declare_parameter("complex_max_cartesian_speed", 0.04)
        self.declare_parameter("complex_max_abs_joint_velocity", 0.30)
        self.declare_parameter("complex_max_control_duration", 120.0)
        self.declare_parameter("complex_max_wall_control_duration", 600.0)
        self.declare_parameter("position_tolerance", 0.001)
        self.declare_parameter("intermediate_waypoint_tolerance", 0.0)
        self.declare_parameter("settle_duration", 0.5)
        self.declare_parameter("success_hold_duration", 0.5)
        self.declare_parameter("intermediate_hold_duration", -1.0)
        self.declare_parameter("zero_hold_duration", 0.5)
        self.declare_parameter("max_control_duration", 30.0)
        self.declare_parameter("max_wall_control_duration", 180.0)
        self.declare_parameter("state_timeout", 0.25)
        self.declare_parameter("startup_timeout", 15.0)
        self.declare_parameter("command_rate", 50.0)
        self.declare_parameter("experiment_id", "cartesian_position_ur3e_001")
        self.declare_parameter("random_seed", 0)
        self.declare_parameter("result_directory", "/workspace/results")
        self.declare_parameter("require_result_record", True)

        self.execute_test = bool(self.get_parameter("execute_test").value)
        self.controller_node = str(self.get_parameter("controller_node").value)
        self.command_topic = str(self.get_parameter("command_topic").value)
        self.joint_states_topic = str(
            self.get_parameter("joint_states_topic").value
        )
        self.required_simulation_node = str(
            self.get_parameter("required_simulation_node").value
        )
        self.ur_type = str(self.get_parameter("ur_type").value)
        model_names_value = self.get_parameter("model_joint_names").value
        self.model_joint_names = tuple(model_names_value or ())
        self.uaibot_mode = str(self.get_parameter("uaibot_mode").value)
        self.onrobot_type = str(self.get_parameter("onrobot_type").value)
        self.task_type = str(self.get_parameter("task_type").value).lower()
        self.trajectory_profile = str(
            self.get_parameter("trajectory_profile").value
        ).lower()
        self.task_frame = get_task_frame_spec(self.onrobot_type)
        self.controlled_frame = self.task_frame.controlled_frame
        self.eef_offset_xyz = self.task_frame.eef_offset_xyz
        self.eef_offset_rpy = self.task_frame.eef_offset_rpy
        self.target_offset = np.asarray(
            self.get_parameter("target_offset").value,
            dtype=float,
        ).reshape(-1)
        self.configured_position_gains = tuple(
            float(value) for value in self.get_parameter("position_gains").value
        )
        self.challenging_position_gains = tuple(
            float(value)
            for value in self.get_parameter("challenging_position_gains").value
        )
        self.position_gains = self.configured_position_gains
        self.task_control_mode = str(
            self.get_parameter("task_control_mode").value
        ).lower()
        self.configured_orientation_gains = tuple(
            float(value)
            for value in self.get_parameter("orientation_gains").value
        )
        self.challenging_orientation_gains = tuple(
            float(value)
            for value in self.get_parameter(
                "challenging_orientation_gains"
            ).value
        )
        self.couple_orientation_gains_to_position = bool(
            self.get_parameter("couple_orientation_gains_to_position").value
        )
        self.configured_max_angular_speed = float(
            self.get_parameter("max_angular_speed").value
        )
        self.orientation_error_mode = str(
            self.get_parameter("orientation_error_mode").value
        ).lower()
        self.grasp_yaw_symmetry_pi = bool(
            self.get_parameter("grasp_yaw_symmetry_pi").value
        )
        self.orientation_gains = self.configured_orientation_gains
        self.max_angular_speed: float | None = None
        self.orientation_target_mode = str(
            self.get_parameter("orientation_target_mode").value
        ).lower()
        self.target_orientation_rpy = tuple(
            float(value)
            for value in self.get_parameter("target_orientation_rpy").value
        )
        self.manipulation_object_frame = str(
            self.get_parameter("manipulation_object_frame").value
        ).lower()
        self.cube_pose_topic = str(
            self.get_parameter("cube_pose_topic").value
        )
        self.cube_pose_timeout = float(
            self.get_parameter("cube_pose_timeout").value
        )
        self.cube_position_scene = np.asarray(
            self.get_parameter("cube_position").value, dtype=float
        ).reshape(-1)
        self.drop_position_scene = np.asarray(
            self.get_parameter("drop_position").value, dtype=float
        ).reshape(-1)
        self.cylinder_position_scene = np.asarray(
            self.get_parameter("cylinder_position").value, dtype=float
        ).reshape(-1)
        self.cube_position = self._scene_position_to_base(
            self.cube_position_scene
        )
        self.drop_position = self._scene_position_to_base(
            self.drop_position_scene
        )
        self.cylinder_position = self._scene_position_to_base(
            self.cylinder_position_scene
        )
        self.manipulation_home_mode = str(
            self.get_parameter("manipulation_home_mode").value
        ).lower()
        self.manipulation_home_position = np.asarray(
            self.get_parameter("manipulation_home_position").value,
            dtype=float,
        ).reshape(-1)
        self.manipulation_home_height = float(
            self.get_parameter("manipulation_home_height").value
        )
        self.manipulation_home_orientation_mode = str(
            self.get_parameter("manipulation_home_orientation_mode").value
        ).lower()
        self.manipulation_grasp_yaw = float(
            self.get_parameter("manipulation_grasp_yaw").value
        )
        self.cylinder_radius = float(
            self.get_parameter("cylinder_radius").value
        )
        self.cylinder_height = float(
            self.get_parameter("cylinder_height").value
        )
        self.cube_size = float(self.get_parameter("cube_size").value)
        self.drop_box_size = np.asarray(
            self.get_parameter("drop_box_size").value, dtype=float
        ).reshape(-1)
        self.drop_box_center_z = float(
            self.get_parameter("drop_box_center_z").value
        )
        self.drop_box_safe_distance = float(
            self.get_parameter("drop_box_safe_distance").value
        )
        self.manipulation_approach_height = float(
            self.get_parameter("manipulation_approach_height").value
        )
        self.manipulation_lift_height = float(
            self.get_parameter("manipulation_lift_height").value
        )
        self.manipulation_drop_approach_height = float(
            self.get_parameter("manipulation_drop_approach_height").value
        )
        self.manipulation_release_height = float(
            self.get_parameter("manipulation_release_height").value
        )
        self.manipulation_retract_height = float(
            self.get_parameter("manipulation_retract_height").value
        )
        self.gripper_open_width = float(
            self.get_parameter("gripper_open_width").value
        )
        self.gripper_grasp_width = float(
            self.get_parameter("gripper_grasp_width").value
        )
        self.gripper_width_topic = str(
            self.get_parameter("gripper_width_topic").value
        )
        self.damping = float(self.get_parameter("damping").value)
        self.controller_mode = str(
            self.get_parameter("controller_mode").value
        ).lower()
        self.qp_absolute_tolerance = float(
            self.get_parameter("qp_absolute_tolerance").value
        )
        self.qp_relative_tolerance = float(
            self.get_parameter("qp_relative_tolerance").value
        )
        self.qp_max_iterations = int(
            self.get_parameter("qp_max_iterations").value
        )
        self.qp_time_limit = float(
            self.get_parameter("qp_time_limit").value
        )
        self.qp_polishing = bool(
            self.get_parameter("qp_polishing").value
        )
        self.self_collision_cbf_mode = str(
            self.get_parameter("self_collision_cbf_mode").value
        ).lower()
        self.self_collision_safe_distance = float(
            self.get_parameter("self_collision_safe_distance").value
        )
        self.self_collision_cbf_gain = float(
            self.get_parameter("self_collision_cbf_gain").value
        )
        self.self_collision_distance_tolerance = float(
            self.get_parameter("self_collision_distance_tolerance").value
        )
        self.self_collision_distance_max_iterations = int(
            self.get_parameter("self_collision_distance_max_iterations").value
        )
        self.self_collision_excluded_pairs = tuple(
            self.get_parameter("self_collision_excluded_pairs").value or ()
        )
        self.self_collision_witness_mode = str(
            self.get_parameter("self_collision_witness_mode").value
        ).lower()
        self.self_collision_witness_topic = str(
            self.get_parameter("self_collision_witness_topic").value
        )
        self.self_collision_witness_frame = str(
            self.get_parameter("self_collision_witness_frame").value
        )
        self.workspace_cbf_mode = str(
            self.get_parameter("workspace_cbf_mode").value
        ).lower()
        self.workspace_bounds = tuple(
            float(value) for value in self.get_parameter("workspace_bounds").value
        )
        self.workspace_safe_margin = float(
            self.get_parameter("workspace_safe_margin").value
        )
        self.workspace_cbf_gain = float(
            self.get_parameter("workspace_cbf_gain").value
        )
        self.workspace_boundary_topic = str(
            self.get_parameter("workspace_boundary_topic").value
        )
        self.workspace_boundary_frame = str(
            self.get_parameter("workspace_boundary_frame").value
        )
        self.workspace_boundary_line_width = float(
            self.get_parameter("workspace_boundary_line_width").value
        )
        self.workspace_boundary_witness_topic = str(
            self.get_parameter("workspace_boundary_witness_topic").value
        )
        self.cylinder_cbf_mode = str(
            self.get_parameter("cylinder_cbf_mode").value
        ).lower()
        self.cylinder_safe_distance = float(
            self.get_parameter("cylinder_safe_distance").value
        )
        self.cylinder_cbf_gain = float(
            self.get_parameter("cylinder_cbf_gain").value
        )
        self.cylinder_witness_mode = str(
            self.get_parameter("cylinder_witness_mode").value
        ).lower()
        self.cylinder_witness_topic = str(
            self.get_parameter("cylinder_witness_topic").value
        )
        self.cylinder_obstacle_topic = str(
            self.get_parameter("cylinder_obstacle_topic").value
        )
        self.cylinder_obstacle_frame = str(
            self.get_parameter("cylinder_obstacle_frame").value
        )
        self.cube_cbf_mode = str(
            self.get_parameter("cube_cbf_mode").value
        ).lower()
        self.cube_safe_distance = float(
            self.get_parameter("cube_safe_distance").value
        )
        self.cube_cbf_gain = float(
            self.get_parameter("cube_cbf_gain").value
        )
        self.cube_cbf_contact_activation_distance = float(
            self.get_parameter("cube_cbf_contact_activation_distance").value
        )
        excluded_pairs_value = self.get_parameter(
            "cube_cbf_excluded_pairs"
        ).value or ()
        if isinstance(excluded_pairs_value, str):
            try:
                parsed_excluded_pairs = ast.literal_eval(excluded_pairs_value)
            except (SyntaxError, ValueError):
                parsed_excluded_pairs = excluded_pairs_value.split(",")
            if isinstance(parsed_excluded_pairs, (list, tuple)):
                excluded_pairs_value = parsed_excluded_pairs
            else:
                excluded_pairs_value = (parsed_excluded_pairs,)
        self.cube_cbf_excluded_pairs = tuple(
            str(value).strip() for value in excluded_pairs_value if str(value).strip()
        )
        self.cube_witness_mode = str(
            self.get_parameter("cube_witness_mode").value
        ).lower()
        self.cube_witness_topic = str(
            self.get_parameter("cube_witness_topic").value
        )
        self.cube_obstacle_topic = str(
            self.get_parameter("cube_obstacle_topic").value
        )
        self.cube_obstacle_frame = str(
            self.get_parameter("cube_obstacle_frame").value
        )
        self.drop_box_obstacle_topic = str(
            self.get_parameter("drop_box_obstacle_topic").value
        )
        self.drop_box_obstacle_frame = str(
            self.get_parameter("drop_box_obstacle_frame").value
        )
        self.drop_box_witness_mode = str(
            self.get_parameter("drop_box_witness_mode").value
        ).lower()
        self.drop_box_witness_topic = str(
            self.get_parameter("drop_box_witness_topic").value
        )
        self.distance_backend = str(
            self.get_parameter("distance_backend").value
        ).strip().lower()
        self.cylinder_distance_backend = str(
            self.get_parameter("cylinder_distance_backend").value
        ).strip().lower()
        self.cube_distance_backend = str(
            self.get_parameter("cube_distance_backend").value
        ).strip().lower()
        self.drop_box_distance_backend = str(
            self.get_parameter("drop_box_distance_backend").value
        ).strip().lower()
        self.self_collision_distance_mode = str(
            self.get_parameter("self_collision_distance_mode").value
        ).strip().lower()
        self.uaibot_distance_mode = str(
            self.get_parameter("uaibot_distance_mode").value
        ).strip().lower()
        self.uaibot_distance_h = float(
            self.get_parameter("uaibot_distance_h").value
        )
        self.uaibot_distance_eps = float(
            self.get_parameter("uaibot_distance_eps").value
        )
        self.uaibot_distance_tolerance = float(
            self.get_parameter("uaibot_distance_tolerance").value
        )
        self.uaibot_distance_max_iterations = int(
            self.get_parameter("uaibot_distance_max_iterations").value
        )
        self.effective_cylinder_distance_backend = DEFAULT_DISTANCE_BACKEND
        self.effective_cube_distance_backend = DEFAULT_DISTANCE_BACKEND
        self.effective_drop_box_distance_backend = DEFAULT_DISTANCE_BACKEND
        self._uaibot_distance_config = UaibotDistanceConfig()
        self.require_cube_verification = bool(
            self.get_parameter("require_cube_verification").value
        )
        self.cube_verification_min_lift_elevation = float(
            self.get_parameter("cube_verification_min_lift_elevation").value
        )
        self.cube_verification_transport_tcp_tolerance = float(
            self.get_parameter(
                "cube_verification_transport_tcp_tolerance"
            ).value
        )
        self.cube_verification_drop_xy_tolerance = float(
            self.get_parameter("cube_verification_drop_xy_tolerance").value
        )
        self.cube_verification_drop_z_tolerance = float(
            self.get_parameter("cube_verification_drop_z_tolerance").value
        )
        self.cube_verification_min_stable_duration = float(
            self.get_parameter("cube_verification_min_stable_duration").value
        )
        self.cube_verification_max_stable_displacement = float(
            self.get_parameter(
                "cube_verification_max_stable_displacement"
            ).value
        )
        self.cube_verification_require_live_pose = bool(
            self.get_parameter("cube_verification_require_live_pose").value
        )
        self.max_cartesian_speed = float(
            self.get_parameter("max_cartesian_speed").value
        )
        self.max_abs_joint_velocity = float(
            self.get_parameter("max_abs_joint_velocity").value
        )
        self.complex_max_cartesian_speed = float(
            self.get_parameter("complex_max_cartesian_speed").value
        )
        self.complex_max_abs_joint_velocity = float(
            self.get_parameter("complex_max_abs_joint_velocity").value
        )
        self.complex_max_control_duration = float(
            self.get_parameter("complex_max_control_duration").value
        )
        self.complex_max_wall_control_duration = float(
            self.get_parameter("complex_max_wall_control_duration").value
        )
        self.position_tolerance = float(
            self.get_parameter("position_tolerance").value
        )
        self.intermediate_waypoint_tolerance = float(
            self.get_parameter("intermediate_waypoint_tolerance").value
        )
        self.settle_duration = float(self.get_parameter("settle_duration").value)
        self.success_hold_duration = float(
            self.get_parameter("success_hold_duration").value
        )
        self.intermediate_hold_duration = float(
            self.get_parameter("intermediate_hold_duration").value
        )
        self.zero_hold_duration = float(
            self.get_parameter("zero_hold_duration").value
        )
        self.max_control_duration = float(
            self.get_parameter("max_control_duration").value
        )
        self.max_wall_control_duration = float(
            self.get_parameter("max_wall_control_duration").value
        )
        self.state_timeout = float(self.get_parameter("state_timeout").value)
        self.startup_timeout = float(self.get_parameter("startup_timeout").value)
        self.command_rate = float(self.get_parameter("command_rate").value)
        self.experiment_id = str(self.get_parameter("experiment_id").value)
        self.random_seed = int(self.get_parameter("random_seed").value)
        self.result_directory = str(
            self.get_parameter("result_directory").value
        )
        self.require_result_record = bool(
            self.get_parameter("require_result_record").value
        )
        self.waypoint_offsets = resolve_trajectory_waypoints(
            self.trajectory_profile,
            self.target_offset,
        )
        self.velocity_profile = resolve_velocity_profile(
            VelocityProfileConfig(
                trajectory_profile=self.trajectory_profile,
                task_type=self.task_type,
                position_gains=self.configured_position_gains,
                challenging_position_gains=self.challenging_position_gains,
                orientation_gains=self.configured_orientation_gains,
                challenging_orientation_gains=(
                    self.challenging_orientation_gains
                ),
                couple_orientation_gains_to_position=(
                    self.couple_orientation_gains_to_position
                ),
                max_angular_speed=self.configured_max_angular_speed,
                manipulation_home_orientation_mode=(
                    self.manipulation_home_orientation_mode
                ),
                orientation_error_mode=self.orientation_error_mode,
                grasp_yaw_symmetry_pi=self.grasp_yaw_symmetry_pi,
                position_tolerance=self.position_tolerance,
                intermediate_waypoint_tolerance=self.intermediate_waypoint_tolerance,
                success_hold_duration=self.success_hold_duration,
                intermediate_hold_duration=self.intermediate_hold_duration,
                settle_duration=self.settle_duration,
                max_cartesian_speed=self.max_cartesian_speed,
                max_abs_joint_velocity=self.max_abs_joint_velocity,
                complex_max_cartesian_speed=self.complex_max_cartesian_speed,
                complex_max_abs_joint_velocity=self.complex_max_abs_joint_velocity,
                max_control_duration=self.max_control_duration,
                max_wall_control_duration=self.max_wall_control_duration,
                complex_max_control_duration=self.complex_max_control_duration,
                complex_max_wall_control_duration=(
                    self.complex_max_wall_control_duration
                ),
            )
        )
        self.position_gains = self.velocity_profile.effective_position_gains
        self.orientation_gains = (
            self.velocity_profile.effective_orientation_gains
        )
        self.max_angular_speed = (
            self.velocity_profile.effective_max_angular_speed
        )
        self.manipulation_home_orientation_mode = (
            self.velocity_profile.manipulation_home_orientation_mode
        )
        self.orientation_error_mode = (
            self.velocity_profile.orientation_error_mode
        )
        self.grasp_yaw_symmetry_pi = (
            self.velocity_profile.grasp_yaw_symmetry_pi
        )
        self.effective_manipulation_grasp_yaw = self.manipulation_grasp_yaw
        self.grasp_yaw_flipped_pi = False
        self.max_cartesian_speed = self.velocity_profile.max_cartesian_speed
        self.max_abs_joint_velocity = (
            self.velocity_profile.max_abs_joint_velocity
        )
        self.max_control_duration = self.velocity_profile.max_control_duration
        self.max_wall_control_duration = (
            self.velocity_profile.max_wall_control_duration
        )

        self._validate_parameters()
        np.random.seed(self.random_seed)
        self.kinematics = UaibotKinematics.create(
            ur_type=self.ur_type,
            model_joint_names=self.model_joint_names,
            eef_offset_xyz=self.eef_offset_xyz,
            eef_offset_rpy=self.eef_offset_rpy,
            mode=self.uaibot_mode,
        )
        if self.kinematics.model_corrections:
            corrections = ", ".join(
                f"{item.parameter}: {item.upstream_value:.5f} -> "
                f"{item.corrected_value:.5f} m"
                for item in self.kinematics.model_corrections
            )
            self.get_logger().info(
                f"Correcoes do modelo cinemático aplicadas: {corrections}."
            )
        self.qp_solver = BoxConstrainedQpSolver(
            absolute_tolerance=self.qp_absolute_tolerance,
            relative_tolerance=self.qp_relative_tolerance,
            max_iterations=self.qp_max_iterations,
            time_limit=self.qp_time_limit,
            polishing=self.qp_polishing,
        )

        self.finished = False
        self.exit_code = 1
        self.phase = Phase.WAITING
        self.start_monotonic = time.monotonic()
        self.phase_start_monotonic = self.start_monotonic
        self.phase_start_sim_seconds: float | None = None
        self.control_start_monotonic: float | None = None
        self.control_start_sim_seconds: float | None = None
        self.controller_joints: tuple[str, ...] | None = None
        self.latest_state: OrderedJointState | None = None
        self.latest_state_receipt: float | None = None
        self.initial_position: np.ndarray | None = None
        self.target_position: np.ndarray | None = None
        self.initial_orientation: np.ndarray | None = None
        self.target_orientation: np.ndarray | None = None
        self.waypoint_index = 0
        self.manipulation_targets: tuple[np.ndarray, ...] = ()
        self.gripper_width = self.gripper_open_width
        self._waypoint_arrivals: list[dict[str, object]] = []
        self._last_position: np.ndarray | None = None
        self.pending_failure: str | None = None
        self._joint_parameter_future = None
        self._last_state_error: str | None = None
        self._last_progress_log = self.start_monotonic
        self._maximum_command = 0.0
        self._tolerance_simulated_seconds: float | None = None
        self._tolerance_wall_seconds: float | None = None
        self._trace_samples: list[dict[str, object]] = []
        self._result_path: str | None = None
        self._last_self_collision_cbf: SelfCollisionCbfConstraints | None = None
        self._last_self_collision_warning = 0.0
        self._self_collision_monitor_invalid_count = 0
        self._last_workspace_cbf: WorkspaceBoundaryCbfConstraints | None = None
        self._last_workspace_witness: WorkspaceBoundaryWitness | None = None
        self._last_cylinder_cbf: CylinderObstacleCbfConstraints | None = None
        self._last_cube_cbf: BoxObstacleCbfConstraints | None = None
        self._last_drop_box_cbf: BoxObstacleCbfConstraints | None = None
        self._last_cube_contact_allowed = False
        self._last_cube_warning = 0.0
        self._last_drop_box_warning = 0.0
        self._last_manipulability: dict[str, float] | None = None
        self._latest_cube_pose_scene: np.ndarray | None = None
        self._latest_cube_orientation_scene: np.ndarray | None = None
        self._latest_cube_pose_receipt: float | None = None
        self._cube_verifier: CubeVerificationTracker | None = None
        self._last_cube_verification: CubeVerificationResult | None = None

        command_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.command_publisher = self.create_publisher(
            Float64MultiArray,
            self.command_topic,
            command_qos,
        )
        self.gripper_width_publisher = self.create_publisher(
            Float64MultiArray,
            self.gripper_width_topic,
            10,
        )
        self.witness_publisher = self.create_publisher(
            MarkerArray,
            self.self_collision_witness_topic,
            10,
        )
        self.workspace_boundary_publisher = self.create_publisher(
            MarkerArray,
            self.workspace_boundary_topic,
            10,
        )
        self.workspace_boundary_witness_publisher = self.create_publisher(
            MarkerArray,
            self.workspace_boundary_witness_topic,
            10,
        )
        self.cylinder_witness_publisher = self.create_publisher(
            MarkerArray,
            self.cylinder_witness_topic,
            10,
        )
        self.cylinder_obstacle_publisher = self.create_publisher(
            MarkerArray,
            self.cylinder_obstacle_topic,
            10,
        )
        self.cube_witness_publisher = self.create_publisher(
            MarkerArray,
            self.cube_witness_topic,
            10,
        )
        self.cube_obstacle_publisher = self.create_publisher(
            MarkerArray,
            self.cube_obstacle_topic,
            10,
        )
        self.drop_box_obstacle_publisher = self.create_publisher(
            MarkerArray,
            self.drop_box_obstacle_topic,
            10,
        )
        self.drop_box_witness_publisher = self.create_publisher(
            MarkerArray,
            self.drop_box_witness_topic,
            10,
        )
        if self.workspace_cbf_mode != "off":
            self.workspace_boundary_publisher.publish(
                build_workspace_boundary_marker_array(
                    self.workspace_bounds,
                    frame_id=self.workspace_boundary_frame,
                    stamp=self.get_clock().now().to_msg(),
                    line_width=self.workspace_boundary_line_width,
                )
            )
        self.create_subscription(
            JointState,
            self.joint_states_topic,
            self._joint_state_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseStamped,
            self.cube_pose_topic,
            self._cube_pose_callback,
            qos_profile_sensor_data,
        )
        controller_name = "/" + self.controller_node.strip("/")
        self.parameter_client = self.create_client(
            GetParameters,
            f"{controller_name}/get_parameters",
        )
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            1.0 / self.command_rate,
            self._tick,
            clock=steady_clock,
        )

        if not self.execute_test:
            self.get_logger().error(
                "Teste desarmado. Execute com execute_test:=true no Gazebo."
            )
            self.finished = True
            self.exit_code = 2
        else:
            self._set_gripper_width(self.gripper_open_width)
            self.get_logger().info(
                f"Ensaio {self.experiment_id} armado; ur_type={self.ur_type}; "
                f"onrobot_type={self.onrobot_type}; "
                f"frame={self.controlled_frame}; "
                f"tarefa={self.task_type}; trajetoria={self.trajectory_profile}; "
                f"waypoints={3 if self.task_type == 'manipulation' else len(self.waypoint_offsets)}; "
                f"modo={self.controller_mode}; "
                f"self_collision_cbf={self.self_collision_cbf_mode}; "
                f"workspace_cbf={self.workspace_cbf_mode}; "
                f"cylinder_cbf={self.cylinder_cbf_mode}; "
                f"cube_cbf={self.cube_cbf_mode}; "
                f"cube_contact_activation={self.cube_cbf_contact_activation_distance:.3f} m; "
                f"grasp_yaw={self.manipulation_grasp_yaw:.3f} rad; "
                f"home_z_max={self.manipulation_home_height:.3f} m; "
                f"position_gains={list(self.position_gains)}; "
                f"tol_inter={self.velocity_profile.intermediate_position_tolerance:.4f} m; "
                f"tol_final={self.position_tolerance:.4f} m; "
                f"hold_inter={self.velocity_profile.intermediate_hold_duration:.3f} s; "
                f"hold_final={self.success_hold_duration:.3f} s; "
                f"uaibot={self.kinematics.mode} "
                f"(solicitado={self.kinematics.requested_mode}); "
                f"seed={self.random_seed}; "
                "pacote=0.6.45; imagem esperada=ur-cbf-jazzy:0.2.0."
            )
            if self.task_type == "manipulation":
                self.get_logger().info(
                    "Objetos: "
                    f"frame={self.manipulation_object_frame}; "
                    f"cubo_cena={self.cube_position_scene.tolist()} -> "
                    f"cubo_base={self.cube_position.tolist()}; "
                    f"cubo_size={self.cube_size:.3f} m; "
                    f"caixa_cena={self.drop_position_scene.tolist()} -> "
                    f"caixa_base={self.drop_position.tolist()}."
                )

    def _scene_position_to_base(self, position: np.ndarray) -> np.ndarray:
        """Converte uma posicao da cena para o frame DH do controlador.

        A cena Gazebo usa ``base_link`` como frame visual. O modelo DH/UAIbot
        usa ``base``; nesta montagem os frames compartilham a origem e diferem
        por uma rotacao de pi em Z, portanto X e Y trocam de sinal.
        """

        converted = np.asarray(position, dtype=float).copy()
        if self.manipulation_object_frame == "base_link":
            converted[:2] *= -1.0
        return converted

    def _validate_parameters(self) -> None:
        positive_values = {
            "damping": self.damping,
            "qp_absolute_tolerance": self.qp_absolute_tolerance,
            "qp_relative_tolerance": self.qp_relative_tolerance,
            "qp_time_limit": self.qp_time_limit,
            "max_cartesian_speed": self.max_cartesian_speed,
            "max_abs_joint_velocity": self.max_abs_joint_velocity,
            "complex_max_cartesian_speed": self.complex_max_cartesian_speed,
            "complex_max_abs_joint_velocity": self.complex_max_abs_joint_velocity,
            "complex_max_control_duration": self.complex_max_control_duration,
            "complex_max_wall_control_duration": (
                self.complex_max_wall_control_duration
            ),
            "position_tolerance": self.position_tolerance,
            "settle_duration": self.settle_duration,
            "success_hold_duration": self.success_hold_duration,
            "zero_hold_duration": self.zero_hold_duration,
            "max_control_duration": self.max_control_duration,
            "max_wall_control_duration": self.max_wall_control_duration,
            "state_timeout": self.state_timeout,
            "startup_timeout": self.startup_timeout,
            "command_rate": self.command_rate,
            "self_collision_safe_distance": self.self_collision_safe_distance,
            "self_collision_cbf_gain": self.self_collision_cbf_gain,
            "self_collision_distance_tolerance": (
                self.self_collision_distance_tolerance
            ),
            "workspace_cbf_gain": self.workspace_cbf_gain,
            "workspace_boundary_line_width": self.workspace_boundary_line_width,
            "cylinder_radius": self.cylinder_radius,
            "cylinder_height": self.cylinder_height,
            "cylinder_safe_distance": self.cylinder_safe_distance,
            "cylinder_cbf_gain": self.cylinder_cbf_gain,
            "cube_size": self.cube_size,
            "cube_safe_distance": self.cube_safe_distance,
            "cube_cbf_gain": self.cube_cbf_gain,
            "cube_cbf_contact_activation_distance": (
                self.cube_cbf_contact_activation_distance
            ),
            "manipulation_home_height": self.manipulation_home_height,
            "cube_verification_min_lift_elevation": (
                self.cube_verification_min_lift_elevation
            ),
            "cube_verification_transport_tcp_tolerance": (
                self.cube_verification_transport_tcp_tolerance
            ),
            "cube_verification_drop_xy_tolerance": (
                self.cube_verification_drop_xy_tolerance
            ),
            "cube_verification_drop_z_tolerance": (
                self.cube_verification_drop_z_tolerance
            ),
            "cube_verification_min_stable_duration": (
                self.cube_verification_min_stable_duration
            ),
            "cube_verification_max_stable_displacement": (
                self.cube_verification_max_stable_displacement
            ),
        }
        for name, value in positive_values.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} deve ser finito e positivo.")
        if (
            self.drop_box_size.size != 3
            or not np.all(np.isfinite(self.drop_box_size))
            or np.any(self.drop_box_size <= 0.0)
        ):
            raise ValueError(
                "drop_box_size deve conter tres dimensoes positivas e finitas."
            )
        if not math.isfinite(self.drop_box_center_z):
            raise ValueError("drop_box_center_z deve ser finito.")
        if (
            not math.isfinite(self.drop_box_safe_distance)
            or self.drop_box_safe_distance < 0.0
        ):
            raise ValueError(
                "drop_box_safe_distance deve ser finita e nao negativa."
            )
        if not self.cube_pose_topic.strip():
            raise ValueError("cube_pose_topic nao pode ser vazio.")
        if not math.isfinite(self.cube_pose_timeout) or self.cube_pose_timeout <= 0.0:
            raise ValueError("cube_pose_timeout deve ser finito e positivo.")
        if self.drop_box_witness_mode not in WITNESS_VISUALIZATION_MODES:
            raise ValueError(
                "drop_box_witness_mode deve ser off, closest ou all."
            )
        if not self.drop_box_witness_topic.strip():
            raise ValueError("drop_box_witness_topic nao pode ser vazio.")
        if (
            self.drop_box_witness_mode != "off"
            and self.drop_box_safe_distance <= 0.0
        ):
            raise ValueError(
                "drop_box_safe_distance deve ser positivo quando o witness da caixa estiver ativo."
            )
        if self.controller_mode not in {"dls", "qp"}:
            raise ValueError("controller_mode deve ser dls ou qp.")
        if self.task_control_mode not in {
            "position",
            "position_vertical",
            "pose",
        }:
            raise ValueError(
                "task_control_mode deve ser position, position_vertical ou pose."
            )
        if self.orientation_target_mode not in {
            "initial",
            "rpy",
            "vertical",
            "vertical_yaw",
        }:
            raise ValueError(
                "orientation_target_mode deve ser initial, vertical, "
                "vertical_yaw ou rpy."
            )
        if not math.isfinite(self.manipulation_grasp_yaw):
            raise ValueError("manipulation_grasp_yaw deve ser finito.")
        if (
            self.orientation_target_mode == "vertical_yaw"
            and self.task_control_mode != "pose"
        ):
            raise ValueError(
                "orientation_target_mode=vertical_yaw requer task_control_mode=pose."
            )
        if self.task_type not in {"cartesian", "manipulation"}:
            raise ValueError("task_type deve ser cartesian ou manipulation.")
        if self.manipulation_object_frame not in {"base", "base_link"}:
            raise ValueError(
                "manipulation_object_frame deve ser base ou base_link."
            )
        if self.manipulation_home_mode not in {"initial", "fixed"}:
            raise ValueError(
                "manipulation_home_mode deve ser initial ou fixed."
            )
        if len(self.position_gains) not in {1, 3} or not all(
            math.isfinite(value) and value > 0.0
            for value in self.position_gains
        ):
            raise ValueError("position_gains deve ter 1 ou 3 valores positivos.")
        if len(self.orientation_gains) not in {1, 3} or not all(
            math.isfinite(value) and value > 0.0
            for value in self.orientation_gains
        ):
            raise ValueError(
                "orientation_gains deve ter 1 ou 3 valores positivos."
            )
        if len(self.target_orientation_rpy) != 3 or not all(
            math.isfinite(value) for value in self.target_orientation_rpy
        ):
            raise ValueError(
                "target_orientation_rpy deve conter tres valores finitos."
            )
        if self.task_type == "manipulation":
            if self.cube_position.size != 3 or not np.all(
                np.isfinite(self.cube_position)
            ):
                raise ValueError("cube_position deve conter tres valores finitos.")
            if self.drop_position.size != 2 or not np.all(
                np.isfinite(self.drop_position)
            ):
                raise ValueError("drop_position deve conter x e y finitos.")
            if self.manipulation_home_position.size != 3 or not np.all(
                np.isfinite(self.manipulation_home_position)
            ):
                raise ValueError(
                    "manipulation_home_position deve conter tres valores finitos."
                )
            for name, value in {
                "manipulation_approach_height": self.manipulation_approach_height,
                "manipulation_lift_height": self.manipulation_lift_height,
                "manipulation_drop_approach_height": self.manipulation_drop_approach_height,
                "manipulation_release_height": self.manipulation_release_height,
                "manipulation_retract_height": self.manipulation_retract_height,
                "gripper_open_width": self.gripper_open_width,
                "gripper_grasp_width": self.gripper_grasp_width,
            }.items():
                if not math.isfinite(value) or value < 0.0:
                    raise ValueError(f"{name} deve ser finito e nao negativo.")
                if (
                    self.onrobot_type == "rg2"
                    and name in {"gripper_open_width", "gripper_grasp_width"}
                    and value > 0.110
                ):
                    raise ValueError(
                        f"{name} deve estar entre 0 e 0.110 m para a RG2."
                    )
            if self.gripper_grasp_width > self.gripper_open_width:
                raise ValueError(
                    "gripper_grasp_width nao pode exceder gripper_open_width."
                )
            if not self.gripper_width_topic.strip():
                raise ValueError("gripper_width_topic nao pode ser vazio.")
        if self.self_collision_cbf_mode not in {"off", "monitor", "enforce"}:
            raise ValueError(
                "self_collision_cbf_mode deve ser off, monitor ou enforce."
            )
        if self.self_collision_witness_mode not in WITNESS_VISUALIZATION_MODES:
            raise ValueError(
                "self_collision_witness_mode deve ser off, closest ou all."
            )
        if not self.self_collision_witness_topic.strip():
            raise ValueError("self_collision_witness_topic nao pode ser vazio.")
        if not self.self_collision_witness_frame.strip():
            raise ValueError("self_collision_witness_frame nao pode ser vazio.")
        if self.workspace_cbf_mode not in {"off", "monitor", "enforce"}:
            raise ValueError(
                "workspace_cbf_mode deve ser off, monitor ou enforce."
            )
        if self.cylinder_cbf_mode not in {"off", "monitor", "enforce"}:
            raise ValueError(
                "cylinder_cbf_mode deve ser off, monitor ou enforce."
            )
        if self.cylinder_witness_mode not in WITNESS_VISUALIZATION_MODES:
            raise ValueError(
                "cylinder_witness_mode deve ser off, closest ou all."
            )
        if not self.cylinder_witness_topic.strip():
            raise ValueError("cylinder_witness_topic nao pode ser vazio.")
        if not self.cylinder_obstacle_topic.strip():
            raise ValueError("cylinder_obstacle_topic nao pode ser vazio.")
        if not self.cylinder_obstacle_frame.strip():
            raise ValueError("cylinder_obstacle_frame nao pode ser vazio.")
        if self.cube_cbf_mode not in {"off", "monitor", "enforce"}:
            raise ValueError(
                "cube_cbf_mode deve ser off, monitor ou enforce."
            )
        if self.cube_witness_mode not in WITNESS_VISUALIZATION_MODES:
            raise ValueError(
                "cube_witness_mode deve ser off, closest ou all."
            )
        if not self.cube_witness_topic.strip():
            raise ValueError("cube_witness_topic nao pode ser vazio.")
        if not self.cube_obstacle_topic.strip():
            raise ValueError("cube_obstacle_topic nao pode ser vazio.")
        if not self.cube_obstacle_frame.strip():
            raise ValueError("cube_obstacle_frame nao pode ser vazio.")
        if not self.drop_box_obstacle_topic.strip():
            raise ValueError("drop_box_obstacle_topic nao pode ser vazio.")
        if not self.drop_box_obstacle_frame.strip():
            raise ValueError("drop_box_obstacle_frame nao pode ser vazio.")
        try:
            self.effective_cylinder_distance_backend = resolve_distance_backend(
                self.distance_backend, self.cylinder_distance_backend
            )
            self.effective_cube_distance_backend = resolve_distance_backend(
                self.distance_backend, self.cube_distance_backend
            )
            self.effective_drop_box_distance_backend = resolve_distance_backend(
                self.distance_backend, self.drop_box_distance_backend
            )
            if self.self_collision_distance_mode not in UAIBOT_DISTANCE_MODES:
                raise UaibotDistanceBackendError(
                    "self_collision_distance_mode deve ser python, auto ou c++."
                )
            self._uaibot_distance_config = UaibotDistanceConfig(
                mode=self.uaibot_distance_mode,
                h=self.uaibot_distance_h,
                eps=self.uaibot_distance_eps,
                tolerance=self.uaibot_distance_tolerance,
                max_iterations=self.uaibot_distance_max_iterations,
            )
        except UaibotDistanceBackendError as error:
            raise ValueError(str(error)) from error
        if self.cylinder_position_scene.size != 2 or not np.all(
            np.isfinite(self.cylinder_position_scene)
        ):
            raise ValueError(
                "cylinder_position deve conter dois valores finitos."
            )
        if self.cylinder_cbf_mode != "off" and (
            self.ur_type,
            self.onrobot_type,
        ) != ("ur3e", "rg2"):
            raise ValueError(
                "A geometria do obstáculo suporta apenas ur3e + rg2."
            )
        if (
            self.cylinder_cbf_mode == "enforce"
            and self.controller_mode != "qp"
        ):
            raise ValueError(
                "cylinder_cbf_mode=enforce requer controller_mode=qp."
            )
        if self.cube_cbf_mode != "off" and (
            self.ur_type,
            self.onrobot_type,
        ) != ("ur3e", "rg2"):
            raise ValueError(
                "A geometria do obstaculo em caixa suporta apenas ur3e + rg2."
            )
        if self.cube_cbf_mode == "enforce" and self.controller_mode != "qp":
            raise ValueError("cube_cbf_mode=enforce requer controller_mode=qp.")
        if len(self.workspace_bounds) != 6:
            raise ValueError(
                "workspace_bounds deve conter [xmin, xmax, ymin, ymax, zmin, zmax]."
            )
        if not math.isfinite(self.workspace_safe_margin) or (
            self.workspace_safe_margin < 0.0
        ):
            raise ValueError("workspace_safe_margin deve ser finita e nao negativa.")
        if not self.workspace_boundary_topic.strip():
            raise ValueError("workspace_boundary_topic nao pode ser vazio.")
        if not self.workspace_boundary_frame.strip():
            raise ValueError("workspace_boundary_frame nao pode ser vazio.")
        if not self.workspace_boundary_witness_topic.strip():
            raise ValueError("workspace_boundary_witness_topic nao pode ser vazio.")
        try:
            formulate_workspace_boundary_cbf(
                (0.0, 0.0, 0.0),
                np.zeros((3, max(1, len(self.model_joint_names)))),
                bounds=self.workspace_bounds,
                safety_margin=self.workspace_safe_margin,
                gain=self.workspace_cbf_gain,
            )
        except WorkspaceBoundaryCbfError as error:
            raise ValueError(str(error)) from error
        if self.self_collision_cbf_mode != "off" and (
            self.ur_type,
            self.onrobot_type,
        ) != ("ur3e", "rg2"):
            raise ValueError(
                "A geometria de autocolisao corrigida suporta apenas ur3e + rg2."
            )
        if (
            self.self_collision_cbf_mode == "enforce"
            and self.controller_mode != "qp"
        ):
            raise ValueError(
                "self_collision_cbf_mode=enforce requer controller_mode=qp."
            )
        if self.qp_max_iterations <= 0:
            raise ValueError("qp_max_iterations deve ser positivo.")
        if self.self_collision_distance_max_iterations <= 0:
            raise ValueError(
                "self_collision_distance_max_iterations deve ser positivo."
            )
        if len(self.model_joint_names) == 0:
            raise ValueError("model_joint_names deve ser configurado explicitamente.")
        if len(set(self.model_joint_names)) != len(self.model_joint_names):
            raise ValueError("model_joint_names contem nomes duplicados.")
        if len(self.eef_offset_xyz) != 3 or not all(
            math.isfinite(value) for value in self.eef_offset_xyz
        ):
            raise ValueError("eef_offset_xyz deve conter tres valores finitos.")
        if len(self.eef_offset_rpy) != 3 or not all(
            math.isfinite(value) for value in self.eef_offset_rpy
        ):
            raise ValueError("eef_offset_rpy deve conter tres valores finitos.")
        if self.target_offset.size != 3 or not np.all(
            np.isfinite(self.target_offset)
        ):
            raise ValueError("target_offset deve conter tres valores finitos.")
        if len(self.position_gains) != 3 or not all(
            math.isfinite(value) and value > 0.0
            for value in self.position_gains
        ):
            raise ValueError("position_gains deve conter tres valores positivos.")
        if self.execute_test and all(
            np.linalg.norm(offset) <= 2.0 * self.position_tolerance
            for offset in self.waypoint_offsets
        ):
            raise ValueError(
                "A trajetoria deve conter ao menos um deslocamento superior "
                "a duas vezes a tolerancia."
            )
        if not self.result_directory.strip():
            raise ValueError("result_directory nao pode ser vazio.")

    def _request_joint_order(self) -> None:
        if self._joint_parameter_future is not None:
            if not self._joint_parameter_future.done():
                return
            try:
                response = self._joint_parameter_future.result()
            except Exception as error:  # pragma: no cover - depende do middleware
                self._finish_failure(
                    f"Falha ao consultar a ordem das juntas: {error}"
                )
                return
            self._joint_parameter_future = None
            if response is None or len(response.values) != 1:
                self._finish_failure("Resposta invalida do parametro joints.")
                return
            value = response.values[0]
            if value.type != ParameterType.PARAMETER_STRING_ARRAY:
                self._finish_failure("Parametro joints nao e uma lista de strings.")
                return
            self.controller_joints = tuple(value.string_array_value)
            try:
                reorder_vector(
                    np.zeros(len(self.model_joint_names)),
                    self.model_joint_names,
                    self.controller_joints,
                )
            except NominalControlError as error:
                self._finish_failure(str(error))
                return
            self.get_logger().info(
                "Ordem do controlador: " + ", ".join(self.controller_joints)
            )
            self.get_logger().info(
                "Ordem do modelo UAIbot: " + ", ".join(self.model_joint_names)
            )
            return

        if self.parameter_client.service_is_ready():
            request = GetParameters.Request()
            request.names = ["joints"]
            self._joint_parameter_future = self.parameter_client.call_async(request)

    def _joint_state_callback(self, message: JointState) -> None:
        if self.controller_joints is None:
            return
        try:
            ordered = reorder_joint_state(
                self.controller_joints,
                message.name,
                message.position,
                message.velocity,
            )
        except JointStateValidationError as error:
            reason = str(error)
            if reason != self._last_state_error:
                self.get_logger().error(reason)
                self._last_state_error = reason
            return
        self._last_state_error = None
        self.latest_state = ordered
        self.latest_state_receipt = time.monotonic()

    def _cube_pose_callback(self, message: PoseStamped) -> None:
        """Armazena a pose publicada pelo modelo dinamico do Gazebo."""

        position = np.array(
            (
                message.pose.position.x,
                message.pose.position.y,
                message.pose.position.z,
            ),
            dtype=float,
        )
        orientation = np.array(
            (
                message.pose.orientation.x,
                message.pose.orientation.y,
                message.pose.orientation.z,
                message.pose.orientation.w,
            ),
            dtype=float,
        )
        norm = float(np.linalg.norm(orientation))
        if (
            not np.all(np.isfinite(position))
            or not np.all(np.isfinite(orientation))
            or not math.isfinite(norm)
            or norm <= 1.0e-12
        ):
            return
        self._latest_cube_pose_scene = position
        self._latest_cube_orientation_scene = orientation / norm
        self._latest_cube_pose_receipt = time.monotonic()

    @staticmethod
    def _quaternion_multiply(
        first: np.ndarray,
        second: np.ndarray,
    ) -> np.ndarray:
        """Multiplica quaternions ROS na ordem ``first * second``."""

        x1, y1, z1, w1 = first
        x2, y2, z2, w2 = second
        return np.array(
            (
                w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            ),
            dtype=float,
        )

    def _current_cube_pose(self) -> tuple[np.ndarray, np.ndarray, str]:
        """Retorna a pose do cubo no frame da CBF e sua origem de dados."""

        fresh = (
            self._latest_cube_pose_scene is not None
            and self._latest_cube_orientation_scene is not None
            and self._latest_cube_pose_receipt is not None
            and time.monotonic() - self._latest_cube_pose_receipt
            <= self.cube_pose_timeout
        )
        if not fresh:
            return (
                self.cube_position.copy(),
                np.array((0.0, 0.0, 0.0, 1.0), dtype=float),
                "static_fallback",
            )

        position = self._scene_position_to_base(self._latest_cube_pose_scene)
        orientation = self._latest_cube_orientation_scene.copy()
        if self.manipulation_object_frame == "base_link":
            # base_link e base compartilham a origem e diferem por Rz(pi).
            orientation = self._quaternion_multiply(
                np.array((0.0, 0.0, 1.0, 0.0), dtype=float),
                orientation,
            )
            orientation /= np.linalg.norm(orientation)
        return position, orientation, "gazebo_pose"

    def _record_cube_verification_sample(
        self,
        *,
        simulated_seconds: float,
        state: KinematicState,
    ) -> None:
        """Registra amostra cronologica do cubo e TCP para verificacao fisica."""

        if self.task_type != "manipulation" or self._cube_verifier is None:
            return
        cube_pos, _, cube_source = self._current_cube_pose()
        if self.waypoint_index == 0:
            phase = "approach"
        elif self.waypoint_index == 1:
            phase = "transport"
        else:
            phase = "post_release"
        self._cube_verifier.record(
            sim_time_s=simulated_seconds,
            waypoint_index=self.waypoint_index,
            phase=phase,
            cube_position_base=cube_pos,
            tcp_position_base=state.position,
            pose_source=cube_source,
        )

    def _state_is_stale(self, now: float) -> bool:
        if self.latest_state_receipt is None:
            return True
        return is_state_stale(
            self.latest_state_receipt,
            now,
            self.state_timeout,
        )

    def _simulation_is_available(self) -> bool:
        required = "/" + self.required_simulation_node.strip("/")
        available = {
            (namespace.rstrip("/") + "/" + name).replace("//", "/")
            for name, namespace in self.get_node_names_and_namespaces()
        }
        return required in available

    def _publish(self, values: tuple[float, ...]) -> None:
        message = Float64MultiArray()
        message.data = list(values)
        self.command_publisher.publish(message)

    def _publish_zero(self) -> None:
        if self.controller_joints is not None:
            self._publish(zero_velocity_command(self.controller_joints))

    def _model_positions(self) -> tuple[float, ...]:
        if self.latest_state is None or self.controller_joints is None:
            raise NominalControlError("Estado articular ainda nao esta disponivel.")
        return reorder_vector(
            self.latest_state.positions,
            self.controller_joints,
            self.model_joint_names,
        )

    def _evaluate_kinematics(
        self,
        model_positions: tuple[float, ...] | None = None,
    ) -> KinematicState:
        positions = (
            self._model_positions()
            if model_positions is None
            else model_positions
        )
        state = self.kinematics.evaluate(positions)
        self._last_position = np.asarray(state.position, dtype=float)
        self._last_manipulability = evaluate_manipulability(
            self._task_jacobian(state)
        )
        return state

    def _is_manipulation_home_waypoint(self) -> bool:
        return (
            self.task_type == "manipulation"
            and len(self.manipulation_targets) > 0
            and self.waypoint_index == len(self.manipulation_targets) - 1
        )

    def _effective_task_control_mode(self) -> str:
        if (
            self._is_manipulation_home_waypoint()
            and self.manipulation_home_orientation_mode == "position_only"
        ):
            return "position"
        return self.task_control_mode

    def _active_target_orientation(self) -> np.ndarray | None:
        if (
            self._is_manipulation_home_waypoint()
            and self.manipulation_home_orientation_mode == "initial"
            and self.initial_orientation is not None
        ):
            return self.initial_orientation
        return self.target_orientation

    def _task_error(self, state: KinematicState) -> np.ndarray:
        """Monta o erro da tarefa posicional, vertical ou de pose completa."""

        if self.target_position is None:
            raise NominalControlError("Alvo cartesiano ainda nao foi definido.")
        position_error = self.target_position - np.asarray(state.position)
        mode = self._effective_task_control_mode()
        if mode == "position":
            return position_error
        active_orientation = self._active_target_orientation()
        if active_orientation is None:
            raise NominalControlError("Alvo de orientacao ainda nao foi definido.")
        if mode == "position_vertical":
            current_axis = np.asarray(state.orientation_matrix[:, 2], dtype=float)
            target_axis = np.asarray(active_orientation[:, 2], dtype=float)
            tilt_error = np.cross(current_axis, target_axis)
            return np.concatenate((position_error, tilt_error[:2]))
        rot_err = (
            rotation_error_log(state.orientation_matrix, active_orientation)
            if self.orientation_error_mode == "log"
            else rotation_error(state.orientation_matrix, active_orientation)
        )
        return np.concatenate((position_error, rot_err))

    @staticmethod
    def _vertical_target_orientation(
        current: np.ndarray,
        yaw: float | None = None,
    ) -> np.ndarray:
        """Constroi uma orientacao com z para baixo e yaw opcional fixo."""

        if yaw is None:
            x_axis = np.asarray(current[:, 0], dtype=float).copy()
            x_axis[2] = 0.0
            norm = float(np.linalg.norm(x_axis))
            if norm < 1e-9:
                x_axis = np.array((1.0, 0.0, 0.0), dtype=float)
            else:
                x_axis /= norm
        else:
            x_axis = np.array((math.cos(yaw), math.sin(yaw), 0.0), dtype=float)
        z_axis = np.array((0.0, 0.0, -1.0), dtype=float)
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= np.linalg.norm(y_axis)
        return np.column_stack((x_axis, y_axis, z_axis))

    def _manipulation_waypoints(self) -> tuple[np.ndarray, ...]:
        """Retorna somente os alvos semanticos cubo, caixa e HOME.

        O deslocamento entre os alvos e deliberadamente direto. A CBF do
        cilindro da mesa continua impondo a distancia segura durante esse
        deslocamento, sem uma pose de aproximacao ou afastamento inserida pelo
        controlador.
        """

        cube = self.cube_position.copy()
        drop = np.array((self.drop_position[0], self.drop_position[1]), dtype=float)
        if self.manipulation_home_mode == "initial":
            if self.initial_position is None:
                raise NominalControlError(
                    "A pose inicial deve ser capturada antes de construir HOME."
                )
            home = self.initial_position.copy()
            # Mantem a projecao horizontal da pose inicial, mas evita retornar
            # a uma altura excessiva que pode alongar ou inviabilizar o ultimo
            # deslocamento do manipulador.
            home[2] = min(home[2], self.manipulation_home_height)
        else:
            home = self.manipulation_home_position.copy()
        return (
            cube.copy(),
            np.array((drop[0], drop[1], self.manipulation_release_height)),
            home,
        )

    def _set_gripper_width(self, width: float) -> None:
        if self.onrobot_type == "rg2":
            self.kinematics.set_gripper_width(width)
        message = Float64MultiArray()
        message.data = [float(width)]
        self.gripper_width_publisher.publish(message)
        self.gripper_width = float(width)
        self.get_logger().info(f"Garra: largura comandada={width:.4f} m.")

    def _task_jacobian(self, state: KinematicState) -> np.ndarray:
        mode = self._effective_task_control_mode()
        if mode == "position":
            return state.translational_jacobian
        if mode == "position_vertical":
            # As duas componentes x/y da velocidade angular alteram o eixo z
            # do TCP. A componente em torno de z é deliberadamente livre,
            # preservando a redundância de yaw durante a manipulação.
            return np.vstack(
                (state.translational_jacobian, state.geometric_jacobian[3:5, :])
            )
        return state.geometric_jacobian

    def _active_waypoint_tolerance(self) -> float:
        return self.velocity_profile.tolerance_for_waypoint(
            self.waypoint_index,
            len(self.waypoint_offsets),
        )

    def _active_hold_abort_tolerance(self) -> float:
        return self.velocity_profile.hold_abort_tolerance_for_waypoint(
            self.waypoint_index,
            len(self.waypoint_offsets),
        )

    def _active_waypoint_hold_duration(self) -> float:
        return self.velocity_profile.hold_duration_for_waypoint(
            self.waypoint_index,
            len(self.waypoint_offsets),
        )

    def _task_gains(self) -> tuple[float, ...]:
        mode = self._effective_task_control_mode()
        if mode == "position":
            return self.position_gains
        if mode == "position_vertical":
            orientation_gains = self.orientation_gains
            if len(orientation_gains) == 1:
                orientation_gains = orientation_gains * 2
            else:
                orientation_gains = orientation_gains[:2]
            return tuple(self.position_gains) + tuple(orientation_gains)
        position_gains = self.position_gains
        orientation_gains = self.orientation_gains
        if len(position_gains) == 1:
            position_gains = position_gains * 3
        if len(orientation_gains) == 1:
            orientation_gains = orientation_gains * 3
        return tuple(position_gains) + tuple(orientation_gains)

    def _evaluate_self_collision_cbf(
        self,
        model_positions: tuple[float, ...],
    ) -> SelfCollisionCbfConstraints | None:
        if self.self_collision_cbf_mode == "off":
            self._last_self_collision_cbf = None
            return None
        try:
            distances = self.kinematics.evaluate_self_collision(
                model_positions,
                tolerance=self.self_collision_distance_tolerance,
                max_iterations=self.self_collision_distance_max_iterations,
                excluded_pair_labels=self.self_collision_excluded_pairs,
                distance_mode=self.self_collision_distance_mode,
                h=(
                    self.uaibot_distance_h
                    if self.self_collision_distance_mode != "python"
                    else 0.0
                ),
                eps=(
                    self.uaibot_distance_eps
                    if self.self_collision_distance_mode != "python"
                    else 0.0
                ),
            )
        except KinematicsError as error:
            if self.self_collision_cbf_mode != "monitor":
                raise
            self._last_self_collision_cbf = None
            self._self_collision_monitor_invalid_count += 1
            now = time.monotonic()
            if now - self._last_self_collision_warning >= 1.0:
                self.get_logger().warning(
                    "Monitoramento de autocolisao indisponivel neste ciclo; "
                    f"preservando o comando nominal: {error}"
                )
                self._last_self_collision_warning = now
            return None
        constraints = formulate_self_collision_cbf(
            distances,
            safe_distance=self.self_collision_safe_distance,
            gain=self.self_collision_cbf_gain,
        )
        self.witness_publisher.publish(
            build_witness_marker_array(
                constraints,
                mode=self.self_collision_witness_mode,
                frame_id=self.self_collision_witness_frame,
                stamp=self.get_clock().now().to_msg(),
                namespace="self_collision",
            )
        )
        self._last_self_collision_cbf = constraints
        return constraints

    def _evaluate_workspace_cbf(
        self,
        state: KinematicState,
        model_positions: np.ndarray,
    ) -> WorkspaceBoundaryCbfConstraints | None:
        if self.workspace_cbf_mode == "off":
            self._last_workspace_cbf = None
            self._last_workspace_witness = None
            return None
        constraints = formulate_workspace_boundary_cbf(
            state.position,
            state.translational_jacobian,
            bounds=self.workspace_bounds,
            safety_margin=self.workspace_safe_margin,
            gain=self.workspace_cbf_gain,
        )
        spheres = evaluate_robot_collision_spheres(
            self.kinematics.robot,
            model_positions,
        )
        witness = closest_workspace_boundary_witness(
            constraints,
            sphere_centers=spheres.centers,
            sphere_radii=spheres.radii,
            sphere_labels=spheres.labels,
        )
        stamp = self.get_clock().now().to_msg()
        self.workspace_boundary_publisher.publish(
            build_workspace_boundary_marker_array(
                self.workspace_bounds,
                frame_id=self.workspace_boundary_frame,
                stamp=stamp,
                line_width=self.workspace_boundary_line_width,
            )
        )
        self.workspace_boundary_witness_publisher.publish(
            build_single_witness_marker_array(
                witness.robot_point,
                witness.boundary_point,
                frame_id=self.workspace_boundary_frame,
                stamp=stamp,
                namespace="workspace_boundary_distance",
                color=(0.15, 0.95, 0.85),
            )
        )
        self._last_workspace_cbf = constraints
        self._last_workspace_witness = witness
        return constraints

    def _drop_box_center(self) -> np.ndarray:
        return np.array(
            (
                self.drop_position[0],
                self.drop_position[1],
                self.drop_box_center_z,
            ),
            dtype=float,
        )

    def _publish_scene_obstacles(self) -> None:
        """Publica mesa, cubo e caixa nos mesmos frames da CBF.

        Os markers são visuais e independem do modo ``off/monitor/enforce``
        das CBFs. Assim o RViz mostra a cena completa durante um ensaio sem
        sugerir que a caixa de deposito já esteja sendo usada como restrição
        diferencial do QP.
        """

        if self.task_type != "manipulation":
            return
        stamp = self.get_clock().now().to_msg()
        cube_position, cube_orientation, _ = self._current_cube_pose()
        self.cylinder_obstacle_publisher.publish(
            build_cylinder_obstacle_marker_array(
                self.cylinder_position,
                self.cylinder_radius,
                self.cylinder_height,
                safe_distance=self.cylinder_safe_distance,
                frame_id=self.cylinder_obstacle_frame,
                stamp=stamp,
                namespace="table_cbf_obstacle",
            )
        )
        self.cube_obstacle_publisher.publish(
            build_box_obstacle_marker_array(
                cube_position,
                (self.cube_size, self.cube_size, self.cube_size),
                safe_distance=self.cube_safe_distance,
                frame_id=self.cube_obstacle_frame,
                stamp=stamp,
                namespace="cube_cbf_obstacle",
                orientation=cube_orientation,
            )
        )
        drop_box_center = self._drop_box_center()
        self.drop_box_obstacle_publisher.publish(
            build_box_obstacle_marker_array(
                drop_box_center,
                self.drop_box_size,
                safe_distance=self.drop_box_safe_distance,
                frame_id=self.drop_box_obstacle_frame,
                stamp=stamp,
                namespace="drop_box_obstacle",
            )
        )

    def _evaluate_drop_box_distance(
        self,
        model_positions: tuple[float, ...],
    ) -> BoxObstacleCbfConstraints | None:
        """Publica a distancia da caixa como diagnostico, sem impor o QP.

        A caixa e o destino da tarefa. Por isso sua barreira serve para
        interpretar a aproximacao no RViz, mas nunca e adicionada a
        ``cbf_blocks``; a colocacao deliberada continuaria impossivel se ela
        fosse tratada como obstaculo rigido.
        """

        # A caixa e um destino, nao um obstaculo permanente. O witness e
        # significativo somente no segundo alvo (indice 1); fora dele, a
        # mensagem DELETEALL evita que uma linha antiga pareca apontar para um
        # objeto inexistente perto do robo.
        if (
            self.task_type != "manipulation"
            or self.drop_box_witness_mode == "off"
            or self.waypoint_index != 1
        ):
            self.drop_box_witness_publisher.publish(build_clear_marker_array())
            self._last_drop_box_cbf = None
            return None
        try:
            distances = self.kinematics.evaluate_box_obstacle(
                model_positions,
                center=self._drop_box_center(),
                size=self.drop_box_size,
                backend=self.effective_drop_box_distance_backend,
                uaibot_config=self._uaibot_distance_config,
                cache_key="drop_box",
            )
            constraints = formulate_box_obstacle_cbf(
                distances,
                safe_distance=self.drop_box_safe_distance,
                gain=1.0,
            )
        except (KinematicsError, BoxObstacleCbfError) as error:
            self.drop_box_witness_publisher.publish(build_clear_marker_array())
            self._last_drop_box_cbf = None
            now = time.monotonic()
            if now - self._last_drop_box_warning >= 1.0:
                self.get_logger().warning(
                    f"Diagnostico da distancia da caixa indisponivel: {error}"
                )
                self._last_drop_box_warning = now
            return None
        self.drop_box_witness_publisher.publish(
            build_witness_marker_array(
                constraints,
                mode=self.drop_box_witness_mode,
                frame_id=self.drop_box_obstacle_frame,
                stamp=self.get_clock().now().to_msg(),
                namespace="drop_box_distance",
            )
        )
        self._last_drop_box_cbf = constraints
        return constraints

    def _evaluate_cylinder_cbf(
        self,
        model_positions: tuple[float, ...],
    ) -> CylinderObstacleCbfConstraints | None:
        if self.cylinder_cbf_mode == "off":
            self._last_cylinder_cbf = None
            return None
        try:
            distances = self.kinematics.evaluate_cylinder_obstacle(
                model_positions,
                center_xy=self.cylinder_position,
                radius=self.cylinder_radius,
                height=self.cylinder_height,
                backend=self.effective_cylinder_distance_backend,
                uaibot_config=self._uaibot_distance_config,
                cache_key="cylinder",
            )
            constraints = formulate_cylinder_obstacle_cbf(
                distances,
                safe_distance=self.cylinder_safe_distance,
                gain=self.cylinder_cbf_gain,
            )
        except (KinematicsError, CylinderObstacleCbfError) as error:
            if self.cylinder_cbf_mode != "monitor":
                raise
            self._last_cylinder_cbf = None
            return None
        self.cylinder_witness_publisher.publish(
            build_witness_marker_array(
                constraints,
                mode=self.cylinder_witness_mode,
                frame_id=self.cylinder_obstacle_frame,
                stamp=self.get_clock().now().to_msg(),
                namespace="table_cbf",
            )
        )
        self._last_cylinder_cbf = constraints
        return constraints

    def _cube_contact_is_allowed(self, state: KinematicState) -> bool:
        """Libera os volumes móveis da RG2 somente no contato final."""

        if not self.cube_cbf_excluded_pairs:
            return False
        if self.task_type != "manipulation":
            return False
        if self.waypoint_index > 0:
            return True
        if self.target_position is None:
            return False
        position_error = float(
            np.linalg.norm(
                np.asarray(self.target_position, dtype=float)
                - np.asarray(state.position, dtype=float)
            )
        )
        return position_error <= self.cube_cbf_contact_activation_distance

    def _evaluate_cube_cbf(
        self,
        model_positions: tuple[float, ...],
        state: KinematicState,
    ) -> BoxObstacleCbfConstraints | None:
        if self.cube_cbf_mode == "off":
            self._last_cube_cbf = None
            self._last_cube_contact_allowed = False
            return None
        contact_allowed = self._cube_contact_is_allowed(state)
        self._last_cube_contact_allowed = contact_allowed
        excluded_pairs = (
            self.cube_cbf_excluded_pairs if contact_allowed else ()
        )
        try:
            cube_center, cube_orientation, _ = self._current_cube_pose()
            distances = self.kinematics.evaluate_box_obstacle(
                model_positions,
                center=cube_center,
                size=(self.cube_size, self.cube_size, self.cube_size),
                excluded_pair_labels=excluded_pairs,
                backend=self.effective_cube_distance_backend,
                uaibot_config=self._uaibot_distance_config,
                orientation=(
                    cube_orientation
                    if self.effective_cube_distance_backend == "uaibot"
                    else None
                ),
                cache_key="cube",
            )
            constraints = formulate_box_obstacle_cbf(
                distances,
                safe_distance=self.cube_safe_distance,
                gain=self.cube_cbf_gain,
            )
            if (
                self.cube_cbf_mode == "enforce"
                and not contact_allowed
                and constraints.minimum_distance < 0.0
            ):
                raise BoxObstacleCbfError(
                    "Penetracao detectada nos volumes protegidos do cubo "
                    "durante a aproximacao; comando interrompido."
                )
        except (KinematicsError, BoxObstacleCbfError) as error:
            if self.cube_cbf_mode != "monitor":
                raise
            self._last_cube_cbf = None
            now = time.monotonic()
            if now - self._last_cube_warning >= 1.0:
                self.get_logger().warning(
                    f"Monitoramento do cubo indisponivel neste ciclo: {error}"
                )
                self._last_cube_warning = now
            return None

        stamp = self.get_clock().now().to_msg()
        self.cube_witness_publisher.publish(
            build_witness_marker_array(
                constraints,
                mode=self.cube_witness_mode,
                frame_id=self.cube_obstacle_frame,
                stamp=stamp,
                namespace="cube_cbf",
            )
        )
        self._last_cube_cbf = constraints
        return constraints

    def _simulation_seconds(self) -> float:
        seconds = self.get_clock().now().nanoseconds * 1e-9
        if not math.isfinite(seconds):
            raise ExperimentDataError("Relogio ROS retornou tempo nao finito.")
        return seconds

    def _control_timing(
        self,
        *,
        now_wall: float | None = None,
        now_simulated: float | None = None,
    ) -> ControlTiming:
        if (
            self.control_start_monotonic is None
            or self.control_start_sim_seconds is None
        ):
            raise ExperimentDataError("Temporizacao de controle ainda nao iniciou.")
        return evaluate_control_timing(
            start_simulated=self.control_start_sim_seconds,
            current_simulated=(
                self._simulation_seconds()
                if now_simulated is None
                else now_simulated
            ),
            start_wall=self.control_start_monotonic,
            current_wall=time.monotonic() if now_wall is None else now_wall,
            max_simulated=self.max_control_duration,
            max_wall=self.max_wall_control_duration,
        )

    def _record_trace(
        self,
        *,
        timing: ControlTiming,
        error: np.ndarray,
        command: tuple[float, ...],
        phase: str,
        cartesian_saturated: bool,
        joint_saturated: bool = False,
        joint_constraint_active: bool = False,
        self_collision_constraint_active: bool = False,
        workspace_constraint_active: bool = False,
        cylinder_constraint_active: bool = False,
        cube_constraint_active: bool = False,
        qp_diagnostics: QpDiagnostics | None = None,
        self_collision_cbf: SelfCollisionCbfConstraints | None = None,
        workspace_cbf: WorkspaceBoundaryCbfConstraints | None = None,
        cylinder_cbf: CylinderObstacleCbfConstraints | None = None,
        cube_cbf: BoxObstacleCbfConstraints | None = None,
        drop_box_cbf: BoxObstacleCbfConstraints | None = None,
    ) -> None:
        self._trace_samples.append(
            {
                "phase": phase,
                "waypoint_index": self.waypoint_index,
                "waypoint_count": len(self.waypoint_offsets),
                "simulated_seconds": timing.simulated_seconds,
                "wall_seconds": timing.wall_seconds,
                "error": [float(value) for value in error],
                "error_norm": float(np.linalg.norm(error)),
                "manipulability": (
                    None
                    if self._last_manipulability is None
                    else dict(self._last_manipulability)
                ),
                "controller_velocity": [float(value) for value in command],
                "cartesian_saturated": bool(cartesian_saturated),
                "joint_saturated": bool(joint_saturated),
                "joint_constraint_active": bool(joint_constraint_active),
                "self_collision_constraint_active": bool(
                    self_collision_constraint_active
                ),
                "workspace_constraint_active": bool(workspace_constraint_active),
                "cylinder_constraint_active": bool(cylinder_constraint_active),
                "cube_constraint_active": bool(cube_constraint_active),
                "self_collision_cbf": (
                    None
                    if self_collision_cbf is None
                    else self_collision_cbf.to_record()
                ),
                "workspace_cbf": (
                    None if workspace_cbf is None else workspace_cbf.to_record()
                ),
                "workspace_witness": (
                    None
                    if workspace_cbf is None or self._last_workspace_witness is None
                    else self._last_workspace_witness.to_record()
                ),
                "cylinder_cbf": (
                    None if cylinder_cbf is None else cylinder_cbf.to_record()
                ),
                "cube_cbf": (
                    None if cube_cbf is None else cube_cbf.to_record()
                ),
                "drop_box_distance": (
                    None
                    if drop_box_cbf is None
                    else drop_box_cbf.to_record()
                ),
                "qp": (
                    None
                    if qp_diagnostics is None
                    else qp_diagnostics.to_record()
                ),
            }
        )

    def _qp_summary(self) -> dict[str, object] | None:
        samples = [
            sample["qp"]
            for sample in self._trace_samples
            if sample.get("qp") is not None
        ]
        if not samples:
            return None
        statuses: dict[str, int] = {}
        for sample in samples:
            status = str(sample["status"])
            statuses[status] = statuses.get(status, 0) + 1
        iterations = [int(sample["iterations"]) for sample in samples]
        solve_times = [float(sample["solve_time"]) for sample in samples]
        run_times = [float(sample["run_time"]) for sample in samples]
        return {
            "solution_count": len(samples),
            "status_counts": statuses,
            "constraint_active_samples": sum(
                bool(sample["active_lower"] or sample["active_upper"])
                for sample in samples
            ),
            "cbf_active_samples": sum(
                bool(sample["active_cbf"]) for sample in samples
            ),
            "mean_iterations": float(np.mean(iterations)),
            "max_iterations": max(iterations),
            "mean_solve_time": float(np.mean(solve_times)),
            "max_solve_time": max(solve_times),
            "mean_run_time": float(np.mean(run_times)),
            "max_run_time": max(run_times),
            "max_bound_violation": max(
                float(sample["max_bound_violation"])
                for sample in samples
            ),
            "max_cbf_violation": max(
                float(sample["max_cbf_violation"])
                for sample in samples
            ),
        }

    def _result_record(
        self,
        *,
        result: str,
        reason: str,
        final_error_norm: float | None,
    ) -> dict[str, object]:
        simulated_seconds = None
        wall_seconds = None
        if self._trace_samples:
            simulated_seconds = self._trace_samples[-1]["simulated_seconds"]
            wall_seconds = self._trace_samples[-1]["wall_seconds"]
        manipulability_samples = [
            sample["manipulability"]
            for sample in self._trace_samples
            if sample.get("manipulability") is not None
        ]
        manipulability_summary = None
        if manipulability_samples:
            manipulability_summary = {
                "minimum_sigma_min": min(
                    float(sample["sigma_min"])
                    for sample in manipulability_samples
                ),
                "maximum_condition_number": max(
                    float(sample["condition_number"])
                    for sample in manipulability_samples
                ),
                "minimum_yoshikawa_index": min(
                    float(sample["yoshikawa_index"])
                    for sample in manipulability_samples
                ),
            }
        return {
            "schema_version": "2.0",
            "experiment_id": self.experiment_id,
            "result": result,
            "reason": reason,
            "software": {
                "docker_image": "ur-cbf-jazzy:0.2.0",
                "control_package": "ur_cbf_control:0.6.45",
                "controller_mode": self.controller_mode,
                "self_collision_cbf_mode": self.self_collision_cbf_mode,
                "self_collision_witness_mode": self.self_collision_witness_mode,
                "workspace_cbf_mode": self.workspace_cbf_mode,
                "cylinder_cbf_mode": self.cylinder_cbf_mode,
                "cube_cbf_mode": self.cube_cbf_mode,
                "osqp": self.qp_solver.solver_version,
                "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
                "ur_type": self.ur_type,
                "onrobot_type": self.onrobot_type,
                "kinematic_model": self.kinematics.model_name,
                "uaibot_requested_mode": self.kinematics.requested_mode,
                "uaibot_effective_mode": self.kinematics.mode,
                "kinematic_model_corrections": [
                    correction.as_record()
                    for correction in self.kinematics.model_corrections
                ],
            },
            "random_seed": self.random_seed,
            "trajectory": {
                "profile": self.trajectory_profile,
                "waypoint_offsets_m": [
                    list(offset) for offset in self.waypoint_offsets
                ],
                "arrivals": list(self._waypoint_arrivals),
            },
            "joint_order": {
                "model": list(self.model_joint_names),
                "controller": list(self.controller_joints or ()),
            },
            "positions": {
                "initial": (
                    None
                    if self.initial_position is None
                    else self.initial_position.tolist()
                ),
                "target": (
                    None
                    if self.target_position is None
                    else self.target_position.tolist()
                ),
                "initial_orientation_matrix": (
                    None
                    if self.initial_orientation is None
                    else self.initial_orientation.tolist()
                ),
                "target_orientation_matrix": (
                    None
                    if self.target_orientation is None
                    else self.target_orientation.tolist()
                ),
                "final": (
                    None
                    if self._last_position is None
                    else self._last_position.tolist()
                ),
            },
            "metrics": {
                "initial_error_norm": (
                    None
                    if self.target_position is None
                    else float(np.linalg.norm(self.waypoint_offsets[0]))
                ),
                "final_error_norm": final_error_norm,
                "max_abs_joint_velocity": self._maximum_command,
                "simulated_seconds": simulated_seconds,
                "wall_seconds": wall_seconds,
                "time_to_tolerance_simulated": (
                    self._tolerance_simulated_seconds
                ),
                "time_to_tolerance_wall": self._tolerance_wall_seconds,
                "qp": self._qp_summary(),
                "self_collision_cbf": (
                    None
                    if self._last_self_collision_cbf is None
                    else self._last_self_collision_cbf.to_record()
                ),
                "workspace_cbf": (
                    None
                    if self._last_workspace_cbf is None
                    else self._last_workspace_cbf.to_record()
                ),
                "cylinder_cbf": (
                    None
                    if self._last_cylinder_cbf is None
                    else self._last_cylinder_cbf.to_record()
                ),
                "cube_cbf": (
                    None
                    if self._last_cube_cbf is None
                    else self._last_cube_cbf.to_record()
                ),
                "drop_box_distance": (
                    None
                    if self._last_drop_box_cbf is None
                    else self._last_drop_box_cbf.to_record()
                ),
                "manipulability": manipulability_summary,
            },
            "cube_verification": (
                None
                if self._last_cube_verification is None
                else self._last_cube_verification.to_dict()
            ),
            "parameters": {
                "trajectory_profile": self.trajectory_profile,
                "task_type": self.task_type,
                "target_offset": self.target_offset.tolist(),
                "position_gains": list(self.position_gains),
                "configured_position_gains": list(
                    self.configured_position_gains
                ),
                "challenging_position_gains": list(
                    self.challenging_position_gains
                ),
                "challenging_position_gains_applied": (
                    self.velocity_profile.challenging_gains_applied
                ),
                "task_control_mode": self.task_control_mode,
                "orientation_gains": list(self.orientation_gains),
                "orientation_target_mode": self.orientation_target_mode,
                "target_orientation_rpy": list(self.target_orientation_rpy),
                "manipulation_grasp_yaw": self.manipulation_grasp_yaw,
                "effective_manipulation_grasp_yaw": (
                    self.effective_manipulation_grasp_yaw
                ),
                "grasp_yaw_symmetry_pi": self.grasp_yaw_symmetry_pi,
                "grasp_yaw_flipped_pi": self.grasp_yaw_flipped_pi,
                "manipulation_object_frame": self.manipulation_object_frame,
                "cube_pose_topic": self.cube_pose_topic,
                "cube_pose_timeout": self.cube_pose_timeout,
                "cube_position_scene": self.cube_position_scene.tolist(),
                "drop_position_scene": self.drop_position_scene.tolist(),
                "cylinder_position_scene": self.cylinder_position_scene.tolist(),
                "cube_position": self.cube_position.tolist(),
                "drop_position": self.drop_position.tolist(),
                "cylinder_position": self.cylinder_position.tolist(),
                "cylinder_radius": self.cylinder_radius,
                "cylinder_height": self.cylinder_height,
                "cylinder_cbf_mode": self.cylinder_cbf_mode,
                "cylinder_safe_distance": self.cylinder_safe_distance,
                "cylinder_cbf_gain": self.cylinder_cbf_gain,
                "cylinder_obstacle_topic": self.cylinder_obstacle_topic,
                "cylinder_obstacle_frame": self.cylinder_obstacle_frame,
                "cube_size": self.cube_size,
                "cube_cbf_mode": self.cube_cbf_mode,
                "cube_safe_distance": self.cube_safe_distance,
                "cube_cbf_gain": self.cube_cbf_gain,
                "cube_cbf_contact_activation_distance": (
                    self.cube_cbf_contact_activation_distance
                ),
                "cube_cbf_contact_allowed_last_cycle": (
                    self._last_cube_contact_allowed
                ),
                "cube_cbf_excluded_pairs": list(self.cube_cbf_excluded_pairs),
                "cube_witness_mode": self.cube_witness_mode,
                "cube_witness_topic": self.cube_witness_topic,
                "cube_obstacle_topic": self.cube_obstacle_topic,
                "cube_obstacle_frame": self.cube_obstacle_frame,
                "drop_box_size": self.drop_box_size.tolist(),
                "drop_box_center_z": self.drop_box_center_z,
                "drop_box_safe_distance": self.drop_box_safe_distance,
                "drop_box_obstacle_topic": self.drop_box_obstacle_topic,
                "drop_box_obstacle_frame": self.drop_box_obstacle_frame,
                "drop_box_witness_mode": self.drop_box_witness_mode,
                "drop_box_witness_topic": self.drop_box_witness_topic,
                "distance_backend": self.distance_backend,
                "cylinder_distance_backend": self.effective_cylinder_distance_backend,
                "cube_distance_backend": self.effective_cube_distance_backend,
                "drop_box_distance_backend": self.effective_drop_box_distance_backend,
                "self_collision_distance_mode": self.self_collision_distance_mode,
                "uaibot_distance_mode": self.uaibot_distance_mode,
                "uaibot_distance_h": self.uaibot_distance_h,
                "uaibot_distance_eps": self.uaibot_distance_eps,
                "uaibot_distance_tolerance": self.uaibot_distance_tolerance,
                "uaibot_distance_max_iterations": (
                    self.uaibot_distance_max_iterations
                ),
                "require_cube_verification": self.require_cube_verification,
                "cube_verification_min_lift_elevation": (
                    self.cube_verification_min_lift_elevation
                ),
                "cube_verification_transport_tcp_tolerance": (
                    self.cube_verification_transport_tcp_tolerance
                ),
                "cube_verification_drop_xy_tolerance": (
                    self.cube_verification_drop_xy_tolerance
                ),
                "cube_verification_drop_z_tolerance": (
                    self.cube_verification_drop_z_tolerance
                ),
                "cube_verification_min_stable_duration": (
                    self.cube_verification_min_stable_duration
                ),
                "cube_verification_max_stable_displacement": (
                    self.cube_verification_max_stable_displacement
                ),
                "cube_verification_require_live_pose": (
                    self.cube_verification_require_live_pose
                ),
                "manipulation_home_mode": self.manipulation_home_mode,
                "manipulation_home_position": (
                    self.manipulation_home_position.tolist()
                ),
                "manipulation_home_height": self.manipulation_home_height,
                "manipulation_approach_height": self.manipulation_approach_height,
                "manipulation_lift_height": self.manipulation_lift_height,
                "manipulation_drop_approach_height": self.manipulation_drop_approach_height,
                "manipulation_release_height": self.manipulation_release_height,
                "manipulation_retract_height": self.manipulation_retract_height,
                "gripper_open_width": self.gripper_open_width,
                "gripper_grasp_width": self.gripper_grasp_width,
                "damping": self.damping,
                "controller_mode": self.controller_mode,
                "qp_absolute_tolerance": self.qp_absolute_tolerance,
                "qp_relative_tolerance": self.qp_relative_tolerance,
                "qp_max_iterations": self.qp_max_iterations,
                "qp_time_limit": self.qp_time_limit,
                "qp_polishing": self.qp_polishing,
                "self_collision_cbf_mode": self.self_collision_cbf_mode,
                "self_collision_safe_distance": (
                    self.self_collision_safe_distance
                ),
                "self_collision_cbf_gain": self.self_collision_cbf_gain,
                "self_collision_distance_tolerance": (
                    self.self_collision_distance_tolerance
                ),
                "self_collision_distance_max_iterations": (
                    self.self_collision_distance_max_iterations
                ),
                "self_collision_excluded_pairs": list(
                    self.self_collision_excluded_pairs
                ),
                "workspace_cbf_mode": self.workspace_cbf_mode,
                "workspace_bounds": list(self.workspace_bounds),
                "workspace_safe_margin": self.workspace_safe_margin,
                "workspace_cbf_gain": self.workspace_cbf_gain,
                "workspace_boundary_topic": self.workspace_boundary_topic,
                "workspace_boundary_frame": self.workspace_boundary_frame,
                "workspace_boundary_line_width": self.workspace_boundary_line_width,
                "workspace_boundary_witness_topic": self.workspace_boundary_witness_topic,
                "max_cartesian_speed": self.max_cartesian_speed,
                "max_abs_joint_velocity": self.max_abs_joint_velocity,
                "position_tolerance": self.position_tolerance,
                "intermediate_waypoint_tolerance": (
                    self.intermediate_waypoint_tolerance
                ),
                "effective_intermediate_waypoint_tolerance": (
                    self.velocity_profile.intermediate_position_tolerance
                ),
                "settle_duration": self.settle_duration,
                "success_hold_duration": self.success_hold_duration,
                "intermediate_hold_duration": self.intermediate_hold_duration,
                "effective_intermediate_hold_duration": (
                    self.velocity_profile.intermediate_hold_duration
                ),
                "zero_hold_duration": self.zero_hold_duration,
                "velocity_profile": self.velocity_profile.to_record(),
                "max_simulated_control_duration": self.max_control_duration,
                "max_wall_control_duration": self.max_wall_control_duration,
                "command_rate": self.command_rate,
                "eef_offset_xyz": list(self.eef_offset_xyz),
                "eef_offset_rpy": list(self.eef_offset_rpy),
                "controlled_frame": self.controlled_frame,
                "uaibot_mode": self.uaibot_mode,
            },
            "samples": self._trace_samples,
        }

    def _save_result(
        self,
        *,
        result: str,
        reason: str,
        final_error_norm: float | None,
    ) -> bool:
        try:
            path = write_experiment_record(
                record=self._result_record(
                    result=result,
                    reason=reason,
                    final_error_norm=final_error_norm,
                ),
                directory=self.result_directory,
                experiment_id=self.experiment_id,
            )
        except ExperimentDataError as error:
            self.get_logger().error(str(error))
            return not self.require_result_record
        self._result_path = str(path)
        self.get_logger().info(f"Resultado experimental salvo em {path}.")
        return True

    def request_abort(self, reason: str) -> None:
        if self.finished or self.phase is Phase.STOPPING:
            return
        self._publish_zero()
        self.pending_failure = reason
        self.phase = Phase.STOPPING
        self.phase_start_monotonic = time.monotonic()
        self.get_logger().error(reason)

    def _finish_failure(self, reason: str) -> None:
        self._publish_zero()
        final_error_norm = None
        if self.target_position is not None and self._last_position is not None:
            state = self._evaluate_kinematics()
            final_error_norm = float(np.linalg.norm(self._task_error(state)))
        if self._cube_verifier is not None:
            self._last_cube_verification = self._cube_verifier.evaluate()
        self._save_result(
            result="rejected",
            reason=reason,
            final_error_norm=final_error_norm,
        )
        self.get_logger().error(f"ENSAIO CARTESIANO REPROVADO: {reason}")
        self.finished = True
        self.exit_code = 1

    def _finish_success(self, state: KinematicState) -> None:
        self._publish_zero()
        error = self._task_error(state)
        timing = self._control_timing()
        self._record_cube_verification_sample(
            simulated_seconds=timing.simulated_seconds,
            state=state,
        )
        if self._cube_verifier is not None:
            self._last_cube_verification = self._cube_verifier.evaluate()
        self._record_trace(
            timing=timing,
            error=error,
            command=zero_velocity_command(self.controller_joints),
            phase="completed",
            cartesian_saturated=False,
            joint_saturated=False,
        )
        final_error_norm = float(np.linalg.norm(error))
        if (
            self.task_type == "manipulation"
            and self.require_cube_verification
            and self._last_cube_verification is not None
            and not self._last_cube_verification.passed
        ):
            reason = (
                "Verificacao fisica do cubo reprovada apesar de sucesso "
                f"cinematico: {self._last_cube_verification.summary_reason}"
            )
            self._save_result(
                result="rejected",
                reason=reason,
                final_error_norm=final_error_norm,
            )
            self.get_logger().error(f"ENSAIO CARTESIANO REPROVADO: {reason}")
            self.finished = True
            self.exit_code = 1
            return
        if not self._save_result(
            result="approved",
            reason="Tolerancia mantida durante a parada.",
            final_error_norm=final_error_norm,
        ):
            self.get_logger().error(
                "ENSAIO CARTESIANO REPROVADO: resultado obrigatorio nao foi salvo."
            )
            self.finished = True
            self.exit_code = 1
            return
        self.get_logger().info(
            "ENSAIO CARTESIANO APROVADO: "
            f"erro_final={final_error_norm:.6f} m; "
            f"max_qdot={self._maximum_command:.6f} rad/s; "
            f"t_sim={timing.simulated_seconds:.3f} s; "
            f"t_real={timing.wall_seconds:.3f} s."
        )
        self.finished = True
        self.exit_code = 0

    def _tick(self) -> None:
        try:
            self._tick_impl()
        except (
            ExperimentDataError,
            KinematicsError,
            NominalControlError,
            QpControlError,
            SelfCollisionCbfError,
            ValueError,
            BoxObstacleCbfError,
        ) as error:
            self.request_abort(f"Falha de controle: {error}")
        except Exception as error:  # pragma: no cover - protecao de ultima camada
            self.request_abort(f"Falha inesperada: {error}")

    def _tick_impl(self) -> None:
        if self.finished:
            return
        now = time.monotonic()
        if self.controller_joints is None:
            self._request_joint_order()
            if now - self.start_monotonic > self.startup_timeout:
                self._finish_failure("Timeout ao obter a ordem das juntas.")
            return
        if self.latest_state is None or self.command_publisher.get_subscription_count() < 1:
            self._publish_zero()
            if now - self.start_monotonic > self.startup_timeout:
                self._finish_failure("Timeout ao aguardar estado ou assinante.")
            return
        if not self._simulation_is_available():
            self._publish_zero()
            if now - self.start_monotonic > self.startup_timeout:
                self._finish_failure(
                    "No de simulacao ausente; o ensaio nao opera no robo real."
                )
            return
        if self.phase is not Phase.STOPPING and self._state_is_stale(now):
            self.request_abort("/joint_states ficou obsoleto; aplicando comando nulo.")

        if self.phase is Phase.WAITING:
            self.phase = Phase.SETTLING
            self.phase_start_monotonic = now
            self.phase_start_sim_seconds = self._simulation_seconds()
            self._publish_zero()
            self.get_logger().info("Estado valido recebido; estabilizando.")
            return

        if self.phase is Phase.SETTLING:
            self._publish_zero()
            settle_timing = evaluate_control_timing(
                start_simulated=self.phase_start_sim_seconds,
                current_simulated=self._simulation_seconds(),
                start_wall=self.phase_start_monotonic,
                current_wall=now,
                max_simulated=self.settle_duration,
                max_wall=self.startup_timeout,
            )
            if settle_timing.wall_limit_reached:
                self._finish_failure(
                    "Tempo real maximo excedido durante a estabilizacao."
                )
                return
            if settle_timing.simulated_limit_reached:
                state = self._evaluate_kinematics()
                self.initial_position = np.asarray(state.position)
                self.initial_orientation = np.asarray(state.orientation_matrix)
                if self.orientation_target_mode == "initial":
                    self.target_orientation = self.initial_orientation.copy()
                elif self.orientation_target_mode in {"vertical", "vertical_yaw"}:
                    resolved_yaw = None
                    if self.orientation_target_mode == "vertical_yaw":
                        (
                            self.effective_manipulation_grasp_yaw,
                            self.grasp_yaw_flipped_pi,
                        ) = resolve_symmetric_grasp_yaw(
                            self.initial_orientation,
                            self.manipulation_grasp_yaw,
                            symmetry_pi=self.grasp_yaw_symmetry_pi,
                        )
                        resolved_yaw = self.effective_manipulation_grasp_yaw
                    self.target_orientation = self._vertical_target_orientation(
                        self.initial_orientation,
                        resolved_yaw,
                    )
                else:
                    self.target_orientation = homogeneous_transform_from_xyz_rpy(
                        (0.0, 0.0, 0.0),
                        self.target_orientation_rpy,
                    )[:3, :3]
                self.waypoint_index = 0
                if self.task_type == "manipulation":
                    self.manipulation_targets = self._manipulation_waypoints()
                    self.waypoint_offsets = tuple(
                        tuple(target - self.initial_position)
                        for target in self.manipulation_targets
                    )
                    self.target_position = self.manipulation_targets[0].copy()
                    initial_cube_pos, _, _ = self._current_cube_pose()
                    self._cube_verifier = CubeVerificationTracker(
                        CubeVerificationConfig(
                            initial_cube_position_base=(
                                float(initial_cube_pos[0]),
                                float(initial_cube_pos[1]),
                                float(initial_cube_pos[2]),
                            ),
                            cylinder_position_base_xy=(
                                float(self.cylinder_position[0]),
                                float(self.cylinder_position[1]),
                            ),
                            drop_position_base_xy=(
                                float(self.drop_position[0]),
                                float(self.drop_position[1]),
                            ),
                            cylinder_radius_m=self.cylinder_radius,
                            cube_size_m=self.cube_size,
                            drop_box_size_m=(
                                float(self.drop_box_size[0]),
                                float(self.drop_box_size[1]),
                                float(self.drop_box_size[2]),
                            ),
                            drop_box_center_z_m=self.drop_box_center_z,
                            min_lift_elevation_m=(
                                self.cube_verification_min_lift_elevation
                            ),
                            transport_tcp_tolerance_m=(
                                self.cube_verification_transport_tcp_tolerance
                            ),
                            drop_xy_tolerance_m=(
                                self.cube_verification_drop_xy_tolerance
                            ),
                            drop_z_tolerance_m=(
                                self.cube_verification_drop_z_tolerance
                            ),
                            min_stable_duration_s=(
                                self.cube_verification_min_stable_duration
                            ),
                            max_stable_displacement_m=(
                                self.cube_verification_max_stable_displacement
                            ),
                            require_live_pose_source=(
                                self.cube_verification_require_live_pose
                            ),
                        )
                    )
                else:
                    self.target_position = (
                        self.initial_position
                        + np.asarray(self.waypoint_offsets[self.waypoint_index])
                    )
                self.phase = Phase.CONTROLLING
                self.phase_start_monotonic = now
                self.control_start_monotonic = now
                self.control_start_sim_seconds = self._simulation_seconds()
                timing = self._control_timing(
                    now_wall=now,
                    now_simulated=self.control_start_sim_seconds,
                )
                initial_error = self._task_error(state)
                self._record_cube_verification_sample(
                    simulated_seconds=timing.simulated_seconds,
                    state=state,
                )
                self._record_trace(
                    timing=timing,
                    error=initial_error,
                    command=zero_velocity_command(self.controller_joints),
                    phase="control_start",
                    cartesian_saturated=False,
                    joint_saturated=False,
                )
                self.get_logger().info(
                    "Posicao inicial="
                    f"{self.initial_position.tolist()}; "
                    f"waypoint={self.waypoint_index + 1}/{len(self.waypoint_offsets)}; "
                    f"alvo={self.target_position.tolist()}; "
                    f"offset={list(self.waypoint_offsets[self.waypoint_index])}; "
                    f"v_cart_max={self.max_cartesian_speed:.3f} m/s; "
                    f"qdot_max={self.max_abs_joint_velocity:.3f} rad/s."
                )
            return

        if self.phase is Phase.CONTROLLING:
            now_simulated = self._simulation_seconds()
            timing = self._control_timing(
                now_wall=now,
                now_simulated=now_simulated,
            )
            model_positions = self._model_positions()
            state = self._evaluate_kinematics(model_positions)
            self._record_cube_verification_sample(
                simulated_seconds=timing.simulated_seconds,
                state=state,
            )
            self._publish_scene_obstacles()
            self_collision_cbf = self._evaluate_self_collision_cbf(
                model_positions
            )
            workspace_cbf = self._evaluate_workspace_cbf(state, model_positions)
            cylinder_cbf = self._evaluate_cylinder_cbf(model_positions)
            cube_cbf = self._evaluate_cube_cbf(model_positions, state)
            drop_box_cbf = self._evaluate_drop_box_distance(model_positions)
            error = self._task_error(state)
            error_norm = float(np.linalg.norm(error))
            active_tolerance = self._active_waypoint_tolerance()
            if error_norm <= active_tolerance:
                self.phase = Phase.HOLDING
                self.phase_start_monotonic = now
                self.phase_start_sim_seconds = now_simulated
                self._tolerance_simulated_seconds = timing.simulated_seconds
                self._tolerance_wall_seconds = timing.wall_seconds
                self._publish_zero()
                self._record_trace(
                    timing=timing,
                    error=error,
                    command=zero_velocity_command(self.controller_joints),
                    phase="tolerance_reached",
                    cartesian_saturated=False,
                    joint_saturated=False,
                    self_collision_cbf=self_collision_cbf,
                    workspace_cbf=workspace_cbf,
                    cylinder_cbf=cylinder_cbf,
                    cube_cbf=cube_cbf,
                    drop_box_cbf=drop_box_cbf,
                )
                self.get_logger().info(
                    f"Tolerancia atingida: erro_tarefa={error_norm:.6f}; "
                    f"tol={active_tolerance:.4f}; "
                    f"t_sim={timing.simulated_seconds:.3f} s; "
                    f"t_real={timing.wall_seconds:.3f} s; validando parada."
                )
                return
            if timing.simulated_limit_reached:
                self._record_trace(
                    timing=timing,
                    error=error,
                    command=zero_velocity_command(self.controller_joints),
                    phase="simulated_timeout",
                    cartesian_saturated=False,
                    joint_saturated=False,
                    self_collision_cbf=self_collision_cbf,
                    workspace_cbf=workspace_cbf,
                )
                self.request_abort(
                    "Tempo simulado maximo de controle excedido."
                )
                return
            if timing.wall_limit_reached:
                self._record_trace(
                    timing=timing,
                    error=error,
                    command=zero_velocity_command(self.controller_joints),
                    phase="wall_timeout",
                    cartesian_saturated=False,
                    joint_saturated=False,
                    self_collision_cbf=self_collision_cbf,
                    workspace_cbf=workspace_cbf,
                )
                self.request_abort(
                    "Tempo real maximo de seguranca do controle excedido."
                )
                return
            qp_diagnostics = None
            joint_constraint_active = False
            self_collision_constraint_active = False
            workspace_constraint_active = False
            cylinder_constraint_active = False
            cube_constraint_active = False
            joint_saturated = False
            common_arguments = {
                "error": error,
                "task_jacobian": self._task_jacobian(state),
                "model_joint_names": self.model_joint_names,
                "controller_joint_names": self.controller_joints,
                "gains": self._task_gains(),
                "damping": self.damping,
                "max_cartesian_speed": self.max_cartesian_speed,
                "max_angular_speed": self.max_angular_speed,
                "max_abs_joint_velocity": self.max_abs_joint_velocity,
            }
            if self.controller_mode == "qp":
                cbf_blocks = []
                if (
                    self.self_collision_cbf_mode == "enforce"
                    and self_collision_cbf is not None
                ):
                    cbf_blocks.append(("self", self_collision_cbf))
                if (
                    self.workspace_cbf_mode == "enforce"
                    and workspace_cbf is not None
                ):
                    cbf_blocks.append(("workspace", workspace_cbf))
                if (
                    self.cylinder_cbf_mode == "enforce"
                    and cylinder_cbf is not None
                ):
                    cbf_blocks.append(("cylinder", cylinder_cbf))
                if self.cube_cbf_mode == "enforce" and cube_cbf is not None:
                    cbf_blocks.append(("cube", cube_cbf))
                if cbf_blocks:
                    common_arguments["cbf_matrix"] = np.vstack(
                        [block.matrix for _, block in cbf_blocks]
                    )
                    common_arguments["cbf_lower_bound"] = np.concatenate(
                        [block.lower_bound for _, block in cbf_blocks]
                    )
                result = compute_qp_position_control(
                    **common_arguments,
                    solver=self.qp_solver,
                )
                qp_diagnostics = result.diagnostics
                joint_constraint_active = result.joint_constraint_active
                active_cbf = set(result.diagnostics.active_cbf)
                offset = 0
                for block_name, block in cbf_blocks:
                    active = any(
                        offset <= index < offset + block.count
                        for index in active_cbf
                    )
                    if block_name == "self":
                        self_collision_constraint_active = active
                    elif block_name == "workspace":
                        workspace_constraint_active = active
                    elif block_name == "cylinder":
                        cylinder_constraint_active = active
                    elif block_name == "cube":
                        cube_constraint_active = active
                    offset += block.count
            else:
                result = compute_position_control(**common_arguments)
                joint_saturated = result.joint_saturated
            self._publish(result.controller_velocity)
            self._maximum_command = max(
                self._maximum_command,
                max(abs(value) for value in result.controller_velocity),
            )
            self._record_trace(
                timing=timing,
                error=error,
                command=result.controller_velocity,
                phase="controlling",
                cartesian_saturated=result.cartesian_saturated,
                joint_saturated=joint_saturated,
                joint_constraint_active=joint_constraint_active,
                self_collision_constraint_active=(
                    self_collision_constraint_active
                ),
                workspace_constraint_active=workspace_constraint_active,
                qp_diagnostics=qp_diagnostics,
                self_collision_cbf=self_collision_cbf,
                workspace_cbf=workspace_cbf,
                cylinder_cbf=cylinder_cbf,
                cylinder_constraint_active=cylinder_constraint_active,
                cube_cbf=cube_cbf,
                cube_constraint_active=cube_constraint_active,
                drop_box_cbf=drop_box_cbf,
            )
            if now - self._last_progress_log >= 1.0:
                real_time_factor = (
                    timing.simulated_seconds / timing.wall_seconds
                    if timing.wall_seconds > 0.0
                    else 0.0
                )
                qp_progress = (
                    ""
                    if qp_diagnostics is None
                    else (
                        f"qp_iter={qp_diagnostics.iterations}; "
                        f"qp_us={1e6 * qp_diagnostics.solve_time:.1f}; "
                    )
                )
                cbf_progress = (
                    ""
                    if self_collision_cbf is None
                    else (
                        f"d_self_min={self_collision_cbf.minimum_distance:.4f} m; "
                        f"h_self_min={self_collision_cbf.minimum_barrier:.4f} m; "
                        f"cbf_ms={1e3 * self_collision_cbf.evaluation_time:.1f}; "
                        f"par={self_collision_cbf.closest_pair}; "
                    )
                )
                workspace_progress = (
                    ""
                    if workspace_cbf is None
                    else (
                        f"d_workspace_min={workspace_cbf.minimum_physical_distance:.4f} m; "
                        f"h_workspace_min={workspace_cbf.minimum_barrier:.4f} m; "
                        f"boundary={workspace_cbf.closest_boundary}; "
                        f"d_workspace_volume={self._last_workspace_witness.signed_distance:.4f} m; "
                        f"workspace_volume={self._last_workspace_witness.primitive_label}; "
                    )
                )
                table_progress = (
                    ""
                    if cylinder_cbf is None
                    else (
                        f"d_table_min={cylinder_cbf.minimum_distance:.4f} m; "
                        f"h_table_min={cylinder_cbf.minimum_barrier:.4f} m; "
                        f"table_par={cylinder_cbf.pair_labels[int(np.argmin(cylinder_cbf.distances))]}; "
                    )
                )
                cube_progress = (
                    ""
                    if cube_cbf is None
                    else (
                        f"d_cube_min={cube_cbf.minimum_distance:.4f} m; "
                        f"h_cube_min={cube_cbf.minimum_barrier:.4f} m; "
                        f"cube_par={cube_cbf.pair_labels[int(np.argmin(cube_cbf.distances))]}; "
                        f"cube_contact={'allowed' if self._last_cube_contact_allowed else 'protected'}; "
                    )
                )
                box_progress = (
                    ""
                    if drop_box_cbf is None
                    else (
                        f"d_box_min={drop_box_cbf.minimum_distance:.4f} m; "
                        f"h_box_min={drop_box_cbf.minimum_barrier:.4f} m; "
                        f"box_par={drop_box_cbf.pair_labels[int(np.argmin(drop_box_cbf.distances))]}; "
                        "box_cbf=monitor_only; "
                    )
                )
                self.get_logger().info(
                    f"waypoint={self.waypoint_index + 1}/"
                    f"{len(self.waypoint_offsets)}; "
                    f"erro_tarefa={result.error_norm:.6f}; "
                    f"cart_sat={result.cartesian_saturated}; "
                    f"joint_sat={joint_saturated}; "
                    f"joint_active={joint_constraint_active}; "
                    f"self_cbf_active={self_collision_constraint_active}; "
                    f"workspace_cbf_active={workspace_constraint_active}; "
                    f"table_cbf_active={cylinder_constraint_active}; "
                    f"cube_cbf_active={cube_constraint_active}; "
                    f"{qp_progress}"
                    f"{cbf_progress}"
                    f"{workspace_progress}"
                    f"{table_progress}"
                    f"{cube_progress}"
                    f"{box_progress}"
                    f"t_sim={timing.simulated_seconds:.3f} s; "
                    f"t_real={timing.wall_seconds:.3f} s; "
                    f"RTF={real_time_factor:.3f}."
                )
                self._last_progress_log = now
            return

        if self.phase is Phase.HOLDING:
            self._publish_zero()
            now_simulated = self._simulation_seconds()
            timing = self._control_timing(
                now_wall=now,
                now_simulated=now_simulated,
            )
            state = self._evaluate_kinematics()
            self._record_cube_verification_sample(
                simulated_seconds=timing.simulated_seconds,
                state=state,
            )
            error = self._task_error(state)
            error_norm = float(np.linalg.norm(error))
            if timing.wall_limit_reached:
                self.request_abort(
                    "Tempo real maximo excedido durante a validacao da parada."
                )
                return
            active_tolerance = self._active_waypoint_tolerance()
            active_hold_abort_tolerance = self._active_hold_abort_tolerance()
            active_hold_duration = self._active_waypoint_hold_duration()
            if error_norm > active_hold_abort_tolerance:
                self._record_trace(
                    timing=timing,
                    error=error,
                    command=zero_velocity_command(self.controller_joints),
                    phase="hold_error",
                    cartesian_saturated=False,
                    joint_saturated=False,
                )
                self.request_abort("Erro cresceu durante a validacao da parada.")
                return
            if active_hold_duration == 0.0:
                hold_reached = True
            else:
                hold_timing = evaluate_control_timing(
                    start_simulated=self.phase_start_sim_seconds,
                    current_simulated=now_simulated,
                    start_wall=self.phase_start_monotonic,
                    current_wall=now,
                    max_simulated=active_hold_duration,
                    max_wall=self.max_wall_control_duration,
                )
                hold_reached = hold_timing.simulated_limit_reached
            if hold_reached:
                if self.task_type == "manipulation":
                    if self.waypoint_index == 0:
                        self._set_gripper_width(self.gripper_grasp_width)
                    elif self.waypoint_index == 1:
                        self._set_gripper_width(self.gripper_open_width)
                self._waypoint_arrivals.append(
                    {
                        "waypoint_index": self.waypoint_index,
                        "offset_m": list(
                            self.waypoint_offsets[self.waypoint_index]
                        ),
                        "simulated_seconds": timing.simulated_seconds,
                        "wall_seconds": timing.wall_seconds,
                        "error_norm_task": error_norm,
                        "tolerance_m": active_tolerance,
                        "hold_duration_s": active_hold_duration,
                    }
                )
                if self.waypoint_index + 1 < len(self.waypoint_offsets):
                    self.waypoint_index += 1
                    if self.task_type == "manipulation":
                        self.target_position = self.manipulation_targets[
                            self.waypoint_index
                        ].copy()
                    else:
                        self.target_position = (
                            self.initial_position
                            + np.asarray(self.waypoint_offsets[self.waypoint_index])
                        )
                    self.phase = Phase.CONTROLLING
                    self.phase_start_monotonic = now
                    self.phase_start_sim_seconds = now_simulated
                    self.get_logger().info(
                        f"Iniciando waypoint {self.waypoint_index + 1}/"
                        f"{len(self.waypoint_offsets)}; "
                        f"alvo={self.target_position.tolist()}; "
                        f"offset={list(self.waypoint_offsets[self.waypoint_index])}."
                    )
                else:
                    self._finish_success(state)
            return

        if self.phase is Phase.STOPPING:
            self._publish_zero()
            if now - self.phase_start_monotonic < self.zero_hold_duration:
                return
            self._finish_failure(self.pending_failure or "Falha nao especificada.")


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    exit_code = 1
    try:
        node = CartesianPositionTest()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node is not None:
            node.request_abort("Interrupcao solicitada pelo operador.")
            deadline = time.monotonic() + node.zero_hold_duration + 0.5
            while rclpy.ok() and not node.finished and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
    except Exception as error:
        print(f"Falha ao iniciar ensaio cartesiano: {error}", file=sys.stderr)
    finally:
        if node is not None:
            exit_code = node.exit_code
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
