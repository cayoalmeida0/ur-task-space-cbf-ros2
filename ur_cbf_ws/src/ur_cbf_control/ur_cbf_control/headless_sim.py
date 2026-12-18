"""Harness de simulacao cinematica headless (sem ROS/Gazebo) para ``ur_cbf_control``.

Reutiliza diretamente os modulos reais do pacote:
- ``UaibotKinematics`` (cinematica direta, Jacobiano geometrico e geometria UR3e+RG2);
- ``VelocityProfileConfig`` / ``resolve_velocity_profile``;
- ``BoxConstrainedQpSolver`` e ``compute_qp_position_control``;
- CBFs de autocolisao, workspace, cilindro (mesa) e caixa (cubo);
- integracao cinematica de ``qdot`` a 50 Hz (sem dinamica de corpo rigido/Gazebo).
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time
from typing import Any, Callable, Mapping, Sequence

import numpy as np
import yaml

from ur_cbf_control.box_obstacle_cbf import (
    BoxObstacleCbfConstraints,
    BoxObstacleCbfError,
    formulate_box_obstacle_cbf,
)
from ur_cbf_control.cube_verification import (
    CubeVerificationConfig,
    CubeVerificationTracker,
)
from ur_cbf_control.cylinder_obstacle_cbf import (
    CylinderObstacleCbfConstraints,
    CylinderObstacleCbfError,
    formulate_cylinder_obstacle_cbf,
)
from ur_cbf_control.kinematics import (
    KinematicState,
    KinematicsError,
    UaibotKinematics,
)
from ur_cbf_control.manipulability import evaluate_manipulability
from ur_cbf_control.nominal_control import (
    NominalControlError,
    rotation_error,
    rotation_error_log,
)
from ur_cbf_control.qp_control import (
    BoxConstrainedQpSolver,
    QpControlError,
    compute_qp_position_control,
)
from ur_cbf_control.scenario_matrix import (
    DEFAULT_CUBE_CBF_EXCLUDED_PAIRS,
    ManipulationScenario,
    generate_scenario_matrix,
)
from ur_cbf_control.self_collision_cbf import (
    SelfCollisionCbfConstraints,
    SelfCollisionCbfError,
    formulate_self_collision_cbf,
)
from ur_cbf_control.task_frames import get_task_frame_spec
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    DEFAULT_UAIBOT_DISTANCE_EPS,
    DEFAULT_UAIBOT_DISTANCE_H,
    DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS,
    DEFAULT_UAIBOT_DISTANCE_MODE,
    DEFAULT_UAIBOT_DISTANCE_TOLERANCE,
    UaibotDistanceConfig,
    resolve_distance_backend,
)
from ur_cbf_control.velocity_profile import (
    VelocityProfileConfig,
    resolve_symmetric_grasp_yaw,
    resolve_velocity_profile,
)
from ur_cbf_control.workspace_boundary import (
    WorkspaceBoundaryCbfConstraints,
    WorkspaceBoundaryCbfError,
    formulate_workspace_boundary_cbf,
)

# Configuracao inicial padrao do UR3e no Gazebo (ur_description/initial_positions.yaml),
# produzindo gripper_tcp em ~[0.000, -0.441, 0.694] m no frame DH 'base'.
DEFAULT_INITIAL_JOINT_POSITIONS: tuple[float, ...] = (
    0.0,
    -1.57,
    0.0,
    -1.57,
    0.0,
    0.0,
)

# Espessura da base da caixa aberta de deposito em worlds/manipulation.sdf.xacro.
DEFAULT_DROP_BOX_BASE_THICKNESS_M = 0.005

WAYPOINT_NAMES: tuple[str, str, str] = ("cube", "drop", "home")

# Indices da amostra representativa deterministica de 12 cenarios da matriz:
# 6 cenarios da grade (cobrindo os 4 cube_xy, 3 alturas, 2 yaws e 2 drops)
# + todos os 6 casos de borda do workspace (indices 48..53).
REPRESENTATIVE_MATRIX_INDICES: tuple[int, ...] = (
    0,
    7,
    17,
    22,
    27,
    44,
    48,
    49,
    50,
    51,
    52,
    53,
)

DEFAULT_YAML_PATH = (
    Path(__file__).resolve().parent.parent / "config" / "cartesian_position.yaml"
)


def load_cartesian_position_defaults(
    yaml_path: str | Path | None = None,
) -> dict[str, Any]:
    """Carrega os parametros padrao de ``config/cartesian_position.yaml``."""

    path = DEFAULT_YAML_PATH if yaml_path is None else Path(yaml_path)
    with path.open("r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)
    return dict(raw["cartesian_position_test"]["ros__parameters"])


def build_original_scenarios() -> tuple[ManipulationScenario, ...]:
    """Retorna especificacoes exatas dos launchers ``manipulation_scenario_01..03``."""

    return (
        ManipulationScenario(
            index=1,
            scenario_id="manipulation_scenario_01_base",
            category="original",
            cube_position=(-0.35, 0.0, 0.17),
            drop_position=(-0.30, 0.18),
            cylinder_position=(-0.35, 0.0),
            cylinder_radius=0.08,
            cylinder_height=0.15,
            cylinder_safe_distance=0.01,
            cube_size=0.04,
            manipulation_grasp_yaw=0.0,
            manipulation_object_frame="base_link",
            manipulation_home_mode="initial",
            manipulation_home_height=0.30,
            manipulation_release_height=0.08,
            trajectory_profile="challenging",
            task_control_mode="pose",
            orientation_target_mode="vertical_yaw",
            self_collision_cbf_mode="enforce",
            workspace_cbf_mode="enforce",
            cylinder_cbf_mode="enforce",
            cube_cbf_mode="enforce",
            cube_safe_distance=0.005,
            cube_cbf_gain=5.0,
            cube_cbf_contact_activation_distance=0.03,
            cube_cbf_excluded_pairs=DEFAULT_CUBE_CBF_EXCLUDED_PAIRS,
            cube_witness_mode="closest",
        ),
        ManipulationScenario(
            index=2,
            scenario_id="manipulation_scenario_02_lateral",
            category="original",
            cube_position=(-0.28, -0.20, 0.22),
            drop_position=(-0.10, 0.33),
            cylinder_position=(-0.28, -0.20),
            cylinder_radius=0.08,
            cylinder_height=0.20,
            cylinder_safe_distance=0.01,
            cube_size=0.04,
            manipulation_grasp_yaw=0.0,
            manipulation_object_frame="base_link",
            manipulation_home_mode="initial",
            manipulation_home_height=0.30,
            manipulation_release_height=0.08,
            trajectory_profile="challenging",
            task_control_mode="pose",
            orientation_target_mode="vertical_yaw",
            self_collision_cbf_mode="enforce",
            workspace_cbf_mode="enforce",
            cylinder_cbf_mode="enforce",
            cube_cbf_mode="enforce",
            cube_safe_distance=0.005,
            cube_cbf_gain=5.0,
            cube_cbf_contact_activation_distance=0.03,
            cube_cbf_excluded_pairs=DEFAULT_CUBE_CBF_EXCLUDED_PAIRS,
            cube_witness_mode="closest",
        ),
        ManipulationScenario(
            index=3,
            scenario_id="manipulation_scenario_03_diagonal",
            category="original",
            cube_position=(-0.18, 0.26, 0.27),
            drop_position=(0.16, -0.27),
            cylinder_position=(-0.18, 0.26),
            cylinder_radius=0.08,
            cylinder_height=0.25,
            cylinder_safe_distance=0.01,
            cube_size=0.04,
            manipulation_grasp_yaw=0.0,
            manipulation_object_frame="base_link",
            manipulation_home_mode="initial",
            manipulation_home_height=0.30,
            manipulation_release_height=0.08,
            trajectory_profile="challenging",
            task_control_mode="pose",
            orientation_target_mode="vertical_yaw",
            self_collision_cbf_mode="enforce",
            workspace_cbf_mode="enforce",
            cylinder_cbf_mode="enforce",
            cube_cbf_mode="enforce",
            cube_safe_distance=0.005,
            cube_cbf_gain=5.0,
            cube_cbf_contact_activation_distance=0.03,
            cube_cbf_excluded_pairs=DEFAULT_CUBE_CBF_EXCLUDED_PAIRS,
            cube_witness_mode="closest",
        ),
    )


def select_representative_matrix_scenarios(
    indices: Sequence[int] = REPRESENTATIVE_MATRIX_INDICES,
) -> tuple[ManipulationScenario, ...]:
    """Seleciona a amostra representativa deterministica da matriz de cenarios."""

    matrix = generate_scenario_matrix()
    return tuple(matrix[int(idx)] for idx in indices)


def _scene_position_to_base(
    position: Sequence[float],
    object_frame: str,
) -> np.ndarray:
    converted = np.asarray(position, dtype=float).copy()
    if object_frame == "base_link":
        converted[:2] *= -1.0
    return converted


def _vertical_target_orientation(
    current: np.ndarray,
    yaw: float | None = None,
) -> np.ndarray:
    """Constroi orientacao com z para baixo e yaw opcional fixo (identica ao no ROS)."""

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


def geodesic_rotation_error_rad(
    current_rotation: np.ndarray,
    target_rotation: np.ndarray,
) -> float:
    """Retorna o angulo geodesico exato (rad) entre duas matrizes de rotacao."""

    relative = target_rotation.T @ current_rotation
    cos_angle = 0.5 * (float(np.trace(relative)) - 1.0)
    cos_angle = min(1.0, max(-1.0, cos_angle))
    return float(math.acos(cos_angle))


@dataclass(frozen=True)
class HeadlessRunConfig:
    """Configuracao de uma execucao headless de um cenario de manipulacao."""

    scenario: ManipulationScenario
    position_gain: float = 1.0
    orientation_gains_override: tuple[float, ...] | None = None
    challenging_orientation_gains: tuple[float, ...] | None = None
    couple_orientation_gains_to_position: bool | None = None
    max_angular_speed: float | None = None
    manipulation_home_orientation_mode: str | None = None
    orientation_error_mode: str | None = None
    grasp_yaw_symmetry_pi: bool | None = None
    require_cube_verification: bool | None = None
    yaml_path: str | Path | None = None
    initial_joint_positions: tuple[float, ...] = DEFAULT_INITIAL_JOINT_POSITIONS
    intermediate_waypoint_tolerance: float | None = None
    intermediate_hold_duration: float | None = None
    success_hold_duration: float | None = None
    max_control_duration: float | None = None
    qp_time_limit: float | None = None
    command_rate_hz: float | None = None
    random_seed: int | None = None
    # Criterios de avaliacao de sucesso (nao alteram tolerancia do controlador).
    target_position_success_threshold_m: float = 0.002
    home_position_success_threshold_m: float = 0.001
    # Permite desativar ou alterar o modo das CBFs em experimentos discriminantes.
    enable_self_collision_cbf: bool = True
    enable_workspace_cbf: bool = True
    enable_cylinder_cbf: bool = True
    enable_cube_cbf: bool = True
    self_collision_cbf_mode_override: str | None = None
    workspace_cbf_mode_override: str | None = None
    cylinder_cbf_mode_override: str | None = None
    cube_cbf_mode_override: str | None = None
    # Backend exclusivo UAIbot (None herda YAML -> uaibot).
    # Smooth Distance: GAP (h=0.001, eps=0.0005) vs Euclidiano (h=0.0, eps=0.0).
    distance_backend: str | None = None
    cylinder_distance_backend: str | None = None
    cube_distance_backend: str | None = None
    drop_box_distance_backend: str | None = None
    self_collision_distance_mode: str | None = None
    uaibot_distance_mode: str | None = None
    uaibot_distance_h: float | None = None
    uaibot_distance_eps: float | None = None
    uaibot_distance_tolerance: float | None = None
    uaibot_distance_max_iterations: int | None = None
    # Opt-in: registra serie temporal por passo para analise/figuras (padrao desligado).
    record_timeseries: bool = False


TIMESERIES_CSV_COLUMNS: tuple[str, ...] = (
    "t_s",
    "waypoint_index",
    "waypoint_name",
    "phase",
    "pos_error_mm",
    "ori_error_deg",
    "tcp_z_mm",
    "cube_z_mm",
    "cube_elevation_mm",
    "gripper_width_mm",
    "h_self_mm",
    "h_workspace_mm",
    "h_cylinder_mm",
    "h_cube_mm",
    "qdot_norm",
    "dqdot_dt_norm_rad_s2",
    "qp_status",
)


def write_timeseries_csv_atomic(
    path: str | Path,
    rows: Sequence[Mapping[str, Any]],
) -> Path:
    """Grava serie temporal em CSV de forma atomica (temp + os.replace)."""

    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{destination.name}.",
        suffix=".tmp",
        dir=str(destination.parent),
    )
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(
                handle,
                fieldnames=TIMESERIES_CSV_COLUMNS,
                extrasaction="ignore",
            )
            writer.writeheader()
            for row in rows:
                formatted = {
                    col: ("" if row.get(col) is None else row.get(col))
                    for col in TIMESERIES_CSV_COLUMNS
                }
                writer.writerow(formatted)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_path, destination)
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return destination


class _CbfFamilyAccumulator:
    """Acumula ``h_min``, ``d_min`` e ativacoes no QP para uma familia de CBF."""

    def __init__(self, mode: str) -> None:
        self.mode = mode
        self.h_min: float | None = None
        self.d_min: float | None = None
        self.h_min_label: str | None = None
        self.h_min_time_s: float | None = None
        self.evaluated_steps: int = 0
        self.active_steps: int = 0

    def update(
        self,
        *,
        h_min_step: float,
        d_min_step: float,
        label: str | None,
        sim_time_s: float,
        active: bool = False,
    ) -> None:
        self.evaluated_steps += 1
        if active:
            self.active_steps += 1
        if self.h_min is None or h_min_step < self.h_min:
            self.h_min = float(h_min_step)
            self.h_min_label = label
            self.h_min_time_s = float(sim_time_s)
        if self.d_min is None or d_min_step < self.d_min:
            self.d_min = float(d_min_step)

    def to_dict(self, control_steps: int) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "h_min_m": self.h_min,
            "d_min_m": self.d_min,
            "closest_at_h_min": self.h_min_label,
            "h_min_time_s": self.h_min_time_s,
            "evaluated_steps": self.evaluated_steps,
            "active_steps": self.active_steps,
            "active_fraction": (
                float(self.active_steps / control_steps) if control_steps > 0 else 0.0
            ),
        }


def compute_run_config_fingerprint(
    config: HeadlessRunConfig,
    defaults: Mapping[str, Any] | None = None,
) -> str:
    """Gera hash SHA-256 deterministico da configuracao efetiva de um cenario.

    Usado pelo modo de retomada (``--resume``) para pular apenas cenarios ja
    concluidos com exatamente a mesma geometria, ganhos, tolerancias, holds,
    modos de CBF e limites.
    """

    resolved_defaults = (
        load_cartesian_position_defaults(config.yaml_path)
        if defaults is None
        else defaults
    )
    scenario = config.scenario
    configured_position_gains = tuple(
        float(v) for v in resolved_defaults["position_gains"]
    )
    if math.isclose(config.position_gain, 1.0, rel_tol=0.0, abs_tol=1e-12):
        challenging_position_gains = tuple(
            float(v) for v in resolved_defaults["challenging_position_gains"]
        )
    else:
        challenging_position_gains = (
            float(config.position_gain),
            float(config.position_gain),
            float(config.position_gain),
        )
    configured_orientation_gains = (
        tuple(float(v) for v in resolved_defaults["orientation_gains"])
        if config.orientation_gains_override is None
        else tuple(float(v) for v in config.orientation_gains_override)
    )
    challenging_orientation_gains = (
        tuple(float(v) for v in resolved_defaults["challenging_orientation_gains"])
        if config.challenging_orientation_gains is None
        else tuple(float(v) for v in config.challenging_orientation_gains)
    )
    couple_ori = (
        bool(resolved_defaults["couple_orientation_gains_to_position"])
        if config.couple_orientation_gains_to_position is None
        else bool(config.couple_orientation_gains_to_position)
    )
    cfg_max_angular_speed = (
        float(resolved_defaults["max_angular_speed"])
        if config.max_angular_speed is None
        else float(config.max_angular_speed)
    )
    cfg_home_ori_mode = (
        str(resolved_defaults["manipulation_home_orientation_mode"])
        if config.manipulation_home_orientation_mode is None
        else str(config.manipulation_home_orientation_mode)
    )
    cfg_ori_err_mode = (
        str(resolved_defaults["orientation_error_mode"])
        if config.orientation_error_mode is None
        else str(config.orientation_error_mode)
    )
    cfg_yaw_sym_pi = (
        bool(resolved_defaults.get("grasp_yaw_symmetry_pi", False))
        if config.grasp_yaw_symmetry_pi is None
        else bool(config.grasp_yaw_symmetry_pi)
    )
    intermediate_tol = (
        float(resolved_defaults["intermediate_waypoint_tolerance"])
        if config.intermediate_waypoint_tolerance is None
        else float(config.intermediate_waypoint_tolerance)
    )
    intermediate_hold = (
        float(resolved_defaults["intermediate_hold_duration"])
        if config.intermediate_hold_duration is None
        else float(config.intermediate_hold_duration)
    )
    success_hold = (
        float(resolved_defaults["success_hold_duration"])
        if config.success_hold_duration is None
        else float(config.success_hold_duration)
    )
    complex_max_duration = (
        float(resolved_defaults["complex_max_control_duration"])
        if config.max_control_duration is None
        else float(config.max_control_duration)
    )
    velocity_profile = resolve_velocity_profile(
        VelocityProfileConfig(
            trajectory_profile=scenario.trajectory_profile,
            task_type="manipulation",
            position_gains=configured_position_gains,
            challenging_position_gains=challenging_position_gains,
            orientation_gains=configured_orientation_gains,
            challenging_orientation_gains=challenging_orientation_gains,
            couple_orientation_gains_to_position=couple_ori,
            max_angular_speed=cfg_max_angular_speed,
            manipulation_home_orientation_mode=cfg_home_ori_mode,
            orientation_error_mode=cfg_ori_err_mode,
            grasp_yaw_symmetry_pi=cfg_yaw_sym_pi,
            position_tolerance=float(resolved_defaults["position_tolerance"]),
            intermediate_waypoint_tolerance=intermediate_tol,
            success_hold_duration=success_hold,
            intermediate_hold_duration=intermediate_hold,
            settle_duration=float(resolved_defaults["settle_duration"]),
            max_cartesian_speed=float(resolved_defaults["max_cartesian_speed"]),
            max_abs_joint_velocity=float(resolved_defaults["max_abs_joint_velocity"]),
            complex_max_cartesian_speed=float(
                resolved_defaults["complex_max_cartesian_speed"]
            ),
            complex_max_abs_joint_velocity=float(
                resolved_defaults["complex_max_abs_joint_velocity"]
            ),
            max_control_duration=float(resolved_defaults["max_control_duration"]),
            max_wall_control_duration=float(
                resolved_defaults["max_wall_control_duration"]
            ),
            complex_max_control_duration=complex_max_duration,
            complex_max_wall_control_duration=float(
                resolved_defaults["complex_max_wall_control_duration"]
            ),
        )
    )
    sc_mode = (
        config.self_collision_cbf_mode_override
        if config.self_collision_cbf_mode_override is not None
        else (
            scenario.self_collision_cbf_mode
            if config.enable_self_collision_cbf
            else "off"
        )
    )
    ws_mode = (
        config.workspace_cbf_mode_override
        if config.workspace_cbf_mode_override is not None
        else (
            scenario.workspace_cbf_mode if config.enable_workspace_cbf else "off"
        )
    )
    cy_mode = (
        config.cylinder_cbf_mode_override
        if config.cylinder_cbf_mode_override is not None
        else (scenario.cylinder_cbf_mode if config.enable_cylinder_cbf else "off")
    )
    cu_mode = (
        config.cube_cbf_mode_override
        if config.cube_cbf_mode_override is not None
        else (scenario.cube_cbf_mode if config.enable_cube_cbf else "off")
    )

    cfg_distance_backend = (
        str(resolved_defaults.get("distance_backend", DEFAULT_DISTANCE_BACKEND))
        if config.distance_backend is None
        else str(config.distance_backend)
    )
    eff_cyl_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(resolved_defaults.get("cylinder_distance_backend", ""))
        if config.cylinder_distance_backend is None
        else str(config.cylinder_distance_backend),
    )
    eff_cube_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(resolved_defaults.get("cube_distance_backend", ""))
        if config.cube_distance_backend is None
        else str(config.cube_distance_backend),
    )
    eff_drop_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(resolved_defaults.get("drop_box_distance_backend", ""))
        if config.drop_box_distance_backend is None
        else str(config.drop_box_distance_backend),
    )
    cfg_sc_dist_mode = (
        str(
            resolved_defaults.get(
                "self_collision_distance_mode", DEFAULT_UAIBOT_DISTANCE_MODE
            )
        )
        if config.self_collision_distance_mode is None
        else str(config.self_collision_distance_mode)
    ).strip().lower()
    cfg_uaibot_dist = UaibotDistanceConfig(
        mode=(
            str(resolved_defaults.get("uaibot_distance_mode", DEFAULT_UAIBOT_DISTANCE_MODE))
            if config.uaibot_distance_mode is None
            else str(config.uaibot_distance_mode)
        ),
        h=(
            float(resolved_defaults.get("uaibot_distance_h", DEFAULT_UAIBOT_DISTANCE_H))
            if config.uaibot_distance_h is None
            else float(config.uaibot_distance_h)
        ),
        eps=(
            float(resolved_defaults.get("uaibot_distance_eps", DEFAULT_UAIBOT_DISTANCE_EPS))
            if config.uaibot_distance_eps is None
            else float(config.uaibot_distance_eps)
        ),
        tolerance=(
            float(
                resolved_defaults.get(
                    "uaibot_distance_tolerance", DEFAULT_UAIBOT_DISTANCE_TOLERANCE
                )
            )
            if config.uaibot_distance_tolerance is None
            else float(config.uaibot_distance_tolerance)
        ),
        max_iterations=(
            int(
                resolved_defaults.get(
                    "uaibot_distance_max_iterations",
                    DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS,
                )
            )
            if config.uaibot_distance_max_iterations is None
            else int(config.uaibot_distance_max_iterations)
        ),
    )
    canonical = {
        "ur_type": str(resolved_defaults["ur_type"]),
        "onrobot_type": str(resolved_defaults["onrobot_type"]),
        "scenario_id": scenario.scenario_id,
        "category": scenario.category,
        "cube_position": [round(float(v), 9) for v in scenario.cube_position],
        "drop_position": [round(float(v), 9) for v in scenario.drop_position],
        "cylinder_position": [round(float(v), 9) for v in scenario.cylinder_position],
        "cylinder_radius": round(float(scenario.cylinder_radius), 9),
        "cylinder_height": round(float(scenario.cylinder_height), 9),
        "cylinder_safe_distance": round(float(scenario.cylinder_safe_distance), 9),
        "cube_size": round(float(scenario.cube_size), 9),
        "manipulation_grasp_yaw": round(float(scenario.manipulation_grasp_yaw), 9),
        "manipulation_object_frame": scenario.manipulation_object_frame,
        "manipulation_home_mode": scenario.manipulation_home_mode,
        "manipulation_home_height": round(float(scenario.manipulation_home_height), 9),
        "manipulation_release_height": round(
            float(scenario.manipulation_release_height), 9
        ),
        "trajectory_profile": scenario.trajectory_profile,
        "task_control_mode": scenario.task_control_mode,
        "orientation_target_mode": scenario.orientation_target_mode,
        "cube_safe_distance": round(float(scenario.cube_safe_distance), 9),
        "cube_cbf_gain": round(float(scenario.cube_cbf_gain), 9),
        "cube_cbf_contact_activation_distance": round(
            float(scenario.cube_cbf_contact_activation_distance), 9
        ),
        "cube_cbf_excluded_pairs": list(scenario.cube_cbf_excluded_pairs),
        "cbf_modes": {
            "self_collision": sc_mode,
            "workspace": ws_mode,
            "cylinder": cy_mode,
            "cube": cu_mode,
        },
        "workspace_bounds": [
            round(float(v), 9) for v in resolved_defaults["workspace_bounds"]
        ],
        "workspace_safe_margin": round(
            float(resolved_defaults["workspace_safe_margin"]), 9
        ),
        "position_gain": round(float(config.position_gain), 9),
        "velocity_profile": velocity_profile.to_record(),
        "qp_time_limit": round(
            float(
                resolved_defaults["qp_time_limit"]
                if config.qp_time_limit is None
                else config.qp_time_limit
            ),
            9,
        ),
        "command_rate_hz": round(
            float(
                resolved_defaults["command_rate"]
                if config.command_rate_hz is None
                else config.command_rate_hz
            ),
            9,
        ),
        "random_seed": int(
            resolved_defaults["random_seed"]
            if config.random_seed is None
            else config.random_seed
        ),
        "initial_joint_positions": [
            round(float(v), 9) for v in config.initial_joint_positions
        ],
        "target_position_success_threshold_m": round(
            float(config.target_position_success_threshold_m), 9
        ),
        "home_position_success_threshold_m": round(
            float(config.home_position_success_threshold_m), 9
        ),
        "require_cube_verification": (
            bool(resolved_defaults.get("require_cube_verification", False))
            if config.require_cube_verification is None
            else bool(config.require_cube_verification)
        ),
        "cube_verification_thresholds": {
            "min_lift_elevation": round(
                float(resolved_defaults.get("cube_verification_min_lift_elevation", 0.010)),
                9,
            ),
            "transport_tcp_tolerance": round(
                float(
                    resolved_defaults.get(
                        "cube_verification_transport_tcp_tolerance", 0.030
                    )
                ),
                9,
            ),
            "drop_xy_tolerance": round(
                float(resolved_defaults.get("cube_verification_drop_xy_tolerance", 0.010)),
                9,
            ),
            "drop_z_tolerance": round(
                float(resolved_defaults.get("cube_verification_drop_z_tolerance", 0.010)),
                9,
            ),
            "min_stable_duration": round(
                float(resolved_defaults.get("cube_verification_min_stable_duration", 1.0)),
                9,
            ),
            "max_stable_displacement": round(
                float(
                    resolved_defaults.get(
                        "cube_verification_max_stable_displacement", 0.002
                    )
                ),
                9,
            ),
        },
        "distance_backend": {
            "global": cfg_distance_backend.strip().lower(),
            "cylinder": eff_cyl_backend,
            "cube": eff_cube_backend,
            "drop_box": eff_drop_backend,
            "self_collision_distance_mode": cfg_sc_dist_mode,
            "uaibot_distance_mode": cfg_uaibot_dist.mode,
            "uaibot_distance_h": round(cfg_uaibot_dist.h, 9),
            "uaibot_distance_eps": round(cfg_uaibot_dist.eps, 9),
            "uaibot_distance_tolerance": round(cfg_uaibot_dist.tolerance, 9),
            "uaibot_distance_max_iterations": cfg_uaibot_dist.max_iterations,
        },
    }
    if config.record_timeseries:
        canonical["record_timeseries"] = True
    encoded = json.dumps(canonical, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def write_json_atomic(path: str | Path, payload: Mapping[str, Any]) -> Path:
    """Grava JSON de forma atomica (arquivo temporario no mesmo diretorio + os.replace)."""

    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    serialized = (
        json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    )
    tmp_name: str | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=destination.parent,
            prefix=f".{destination.name}.",
            suffix=".tmp",
            delete=False,
        ) as handle:
            tmp_name = handle.name
            handle.write(serialized)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, destination)
    except Exception:
        if tmp_name is not None:
            try:
                Path(tmp_name).unlink(missing_ok=True)
            except OSError:
                pass
        raise
    return destination


def load_resumable_runs(
    path: str | Path,
) -> dict[tuple[str, str], dict[str, Any]]:
    """Carrega resultados ja concluidos de um JSON de benchmark para retomada.

    Indexa por ``(scenario_id, config_fingerprint)``. Se o arquivo nao existir,
    retorna dicionario vazio.
    """

    source = Path(path)
    if not source.exists():
        return {}
    raw = json.loads(source.read_text(encoding="utf-8"))
    runs = raw.get("runs") if isinstance(raw, Mapping) else None
    if not isinstance(runs, list):
        return {}
    indexed: dict[tuple[str, str], dict[str, Any]] = {}
    for entry in runs:
        if not isinstance(entry, Mapping):
            continue
        scenario_id = entry.get("scenario_id")
        fingerprint = entry.get("config_fingerprint")
        if isinstance(scenario_id, str) and scenario_id and isinstance(fingerprint, str) and fingerprint:
            indexed[(scenario_id, fingerprint)] = dict(entry)
    return indexed


def run_headless_scenario(config: HeadlessRunConfig) -> dict[str, Any]:
    """Executa uma simulacao cinematica headless completa a 50 Hz e retorna resumo JSON."""

    wall_start = time.perf_counter()
    defaults = load_cartesian_position_defaults(config.yaml_path)
    config_fingerprint = compute_run_config_fingerprint(config, defaults)
    scenario = config.scenario

    ur_type = str(defaults["ur_type"])
    onrobot_type = str(defaults["onrobot_type"])
    model_joint_names = tuple(str(name) for name in defaults["model_joint_names"])
    uaibot_mode = str(defaults["uaibot_mode"])
    random_seed = (
        int(defaults["random_seed"])
        if config.random_seed is None
        else int(config.random_seed)
    )
    command_rate = (
        float(defaults["command_rate"])
        if config.command_rate_hz is None
        else float(config.command_rate_hz)
    )
    dt = 1.0 / command_rate

    # Resolve perfil de velocidade exatamente como cartesian_position_test.py.
    configured_position_gains = tuple(float(v) for v in defaults["position_gains"])
    if math.isclose(config.position_gain, 1.0, rel_tol=0.0, abs_tol=1e-12):
        challenging_position_gains = tuple(
            float(v) for v in defaults["challenging_position_gains"]
        )
    else:
        challenging_position_gains = (
            float(config.position_gain),
            float(config.position_gain),
            float(config.position_gain),
        )

    intermediate_tol = (
        float(defaults["intermediate_waypoint_tolerance"])
        if config.intermediate_waypoint_tolerance is None
        else float(config.intermediate_waypoint_tolerance)
    )
    intermediate_hold = (
        float(defaults["intermediate_hold_duration"])
        if config.intermediate_hold_duration is None
        else float(config.intermediate_hold_duration)
    )
    success_hold = (
        float(defaults["success_hold_duration"])
        if config.success_hold_duration is None
        else float(config.success_hold_duration)
    )
    complex_max_duration = (
        float(defaults["complex_max_control_duration"])
        if config.max_control_duration is None
        else float(config.max_control_duration)
    )

    configured_orientation_gains = (
        tuple(float(v) for v in defaults["orientation_gains"])
        if config.orientation_gains_override is None
        else tuple(float(v) for v in config.orientation_gains_override)
    )
    challenging_orientation_gains = (
        tuple(float(v) for v in defaults["challenging_orientation_gains"])
        if config.challenging_orientation_gains is None
        else tuple(float(v) for v in config.challenging_orientation_gains)
    )
    couple_ori = (
        bool(defaults["couple_orientation_gains_to_position"])
        if config.couple_orientation_gains_to_position is None
        else bool(config.couple_orientation_gains_to_position)
    )
    cfg_max_angular_speed = (
        float(defaults["max_angular_speed"])
        if config.max_angular_speed is None
        else float(config.max_angular_speed)
    )
    cfg_home_ori_mode = (
        str(defaults["manipulation_home_orientation_mode"])
        if config.manipulation_home_orientation_mode is None
        else str(config.manipulation_home_orientation_mode)
    )
    cfg_ori_err_mode = (
        str(defaults["orientation_error_mode"])
        if config.orientation_error_mode is None
        else str(config.orientation_error_mode)
    )
    cfg_yaw_sym_pi = (
        bool(defaults.get("grasp_yaw_symmetry_pi", False))
        if config.grasp_yaw_symmetry_pi is None
        else bool(config.grasp_yaw_symmetry_pi)
    )

    velocity_profile = resolve_velocity_profile(
        VelocityProfileConfig(
            trajectory_profile=scenario.trajectory_profile,
            task_type="manipulation",
            position_gains=configured_position_gains,
            challenging_position_gains=challenging_position_gains,
            orientation_gains=configured_orientation_gains,
            challenging_orientation_gains=challenging_orientation_gains,
            couple_orientation_gains_to_position=couple_ori,
            max_angular_speed=cfg_max_angular_speed,
            manipulation_home_orientation_mode=cfg_home_ori_mode,
            orientation_error_mode=cfg_ori_err_mode,
            grasp_yaw_symmetry_pi=cfg_yaw_sym_pi,
            position_tolerance=float(defaults["position_tolerance"]),
            intermediate_waypoint_tolerance=intermediate_tol,
            success_hold_duration=success_hold,
            intermediate_hold_duration=intermediate_hold,
            settle_duration=float(defaults["settle_duration"]),
            max_cartesian_speed=float(defaults["max_cartesian_speed"]),
            max_abs_joint_velocity=float(defaults["max_abs_joint_velocity"]),
            complex_max_cartesian_speed=float(defaults["complex_max_cartesian_speed"]),
            complex_max_abs_joint_velocity=float(
                defaults["complex_max_abs_joint_velocity"]
            ),
            max_control_duration=float(defaults["max_control_duration"]),
            max_wall_control_duration=float(defaults["max_wall_control_duration"]),
            complex_max_control_duration=complex_max_duration,
            complex_max_wall_control_duration=float(
                defaults["complex_max_wall_control_duration"]
            ),
        )
    )

    orientation_gains = velocity_profile.effective_orientation_gains
    effective_max_angular_speed = velocity_profile.effective_max_angular_speed
    home_ori_mode = velocity_profile.manipulation_home_orientation_mode
    ori_err_mode = velocity_profile.orientation_error_mode
    yaw_sym_pi = velocity_profile.grasp_yaw_symmetry_pi
    pose_task_gains = tuple(velocity_profile.effective_position_gains) + tuple(
        orientation_gains
    )
    position_only_gains = tuple(velocity_profile.effective_position_gains)

    # Inicializa cinematica UAIbot e solver OSQP com os mesmos parametros do no ROS.
    np.random.seed(random_seed)
    task_frame = get_task_frame_spec(onrobot_type)
    kinematics = UaibotKinematics.create(
        ur_type=ur_type,
        model_joint_names=model_joint_names,
        eef_offset_xyz=task_frame.eef_offset_xyz,
        eef_offset_rpy=task_frame.eef_offset_rpy,
        mode=uaibot_mode,
    )
    gripper_open_width = float(defaults["gripper_open_width"])
    gripper_grasp_width = float(defaults["gripper_grasp_width"])
    if onrobot_type == "rg2":
        kinematics.set_gripper_width(gripper_open_width)

    yaml_qp_time_limit = float(defaults["qp_time_limit"])
    effective_qp_time_limit = (
        yaml_qp_time_limit
        if config.qp_time_limit is None
        else float(config.qp_time_limit)
    )
    solver = BoxConstrainedQpSolver(
        absolute_tolerance=float(defaults["qp_absolute_tolerance"]),
        relative_tolerance=float(defaults["qp_relative_tolerance"]),
        max_iterations=int(defaults["qp_max_iterations"]),
        time_limit=effective_qp_time_limit,
        polishing=bool(defaults["qp_polishing"]),
    )

    # Converte geometria da cena para frame DH 'base'.
    cube_base = _scene_position_to_base(
        scenario.cube_position,
        scenario.manipulation_object_frame,
    )
    drop_base_xy = _scene_position_to_base(
        scenario.drop_position,
        scenario.manipulation_object_frame,
    )
    cylinder_base_xy = _scene_position_to_base(
        scenario.cylinder_position,
        scenario.manipulation_object_frame,
    )
    drop_cube_rest_base = np.array(
        (
            float(drop_base_xy[0]),
            float(drop_base_xy[1]),
            DEFAULT_DROP_BOX_BASE_THICKNESS_M + 0.5 * float(scenario.cube_size),
        ),
        dtype=float,
    )
    released_cube_rest_base = drop_cube_rest_base.copy()
    effective_require_cube_verification = (
        bool(defaults.get("require_cube_verification", False))
        if config.require_cube_verification is None
        else bool(config.require_cube_verification)
    )
    drop_box_size_cfg = tuple(float(v) for v in defaults.get("drop_box_size", (0.08, 0.08, 0.04)))
    drop_box_center_z_cfg = float(defaults.get("drop_box_center_z", 0.02))
    cube_verifier = CubeVerificationTracker(
        CubeVerificationConfig(
            initial_cube_position_base=(
                float(cube_base[0]),
                float(cube_base[1]),
                float(cube_base[2]),
            ),
            cylinder_position_base_xy=(
                float(cylinder_base_xy[0]),
                float(cylinder_base_xy[1]),
            ),
            drop_position_base_xy=(
                float(drop_base_xy[0]),
                float(drop_base_xy[1]),
            ),
            cylinder_radius_m=float(scenario.cylinder_radius),
            cube_size_m=float(scenario.cube_size),
            drop_box_size_m=(
                drop_box_size_cfg[0],
                drop_box_size_cfg[1],
                drop_box_size_cfg[2],
            ),
            drop_box_center_z_m=drop_box_center_z_cfg,
            drop_box_base_thickness_m=DEFAULT_DROP_BOX_BASE_THICKNESS_M,
            min_lift_elevation_m=float(
                defaults.get("cube_verification_min_lift_elevation", 0.010)
            ),
            transport_tcp_tolerance_m=float(
                defaults.get("cube_verification_transport_tcp_tolerance", 0.030)
            ),
            drop_xy_tolerance_m=float(
                defaults.get("cube_verification_drop_xy_tolerance", 0.010)
            ),
            drop_z_tolerance_m=float(
                defaults.get("cube_verification_drop_z_tolerance", 0.010)
            ),
            min_stable_duration_s=float(
                defaults.get("cube_verification_min_stable_duration", 1.0)
            ),
            max_stable_displacement_m=float(
                defaults.get("cube_verification_max_stable_displacement", 0.002)
            ),
            require_live_pose_source=False,
        )
    )

    # Estado inicial e construcao dos 3 waypoints (cubo -> deposito -> HOME).
    q = np.asarray(config.initial_joint_positions, dtype=float).copy()
    initial_state = kinematics.evaluate(q)
    initial_position = np.asarray(initial_state.position, dtype=float)
    initial_orientation = np.asarray(initial_state.orientation_matrix, dtype=float)

    effective_grasp_yaw = float(scenario.manipulation_grasp_yaw)
    grasp_yaw_flipped_pi = False
    if scenario.orientation_target_mode == "vertical_yaw":
        effective_grasp_yaw, grasp_yaw_flipped_pi = resolve_symmetric_grasp_yaw(
            initial_orientation,
            scenario.manipulation_grasp_yaw,
            symmetry_pi=yaw_sym_pi,
        )
        target_orientation = _vertical_target_orientation(
            initial_orientation,
            effective_grasp_yaw,
        )
    elif scenario.orientation_target_mode == "vertical":
        target_orientation = _vertical_target_orientation(initial_orientation, None)
    else:
        target_orientation = initial_orientation.copy()

    home_position = initial_position.copy()
    if scenario.manipulation_home_mode == "initial":
        home_position[2] = min(home_position[2], float(scenario.manipulation_home_height))
    else:
        home_position = np.asarray(defaults["manipulation_home_position"], dtype=float)

    waypoints: tuple[np.ndarray, np.ndarray, np.ndarray] = (
        cube_base.copy(),
        np.array(
            (
                float(drop_base_xy[0]),
                float(drop_base_xy[1]),
                float(scenario.manipulation_release_height),
            ),
            dtype=float,
        ),
        home_position.copy(),
    )

    # Modos efetivos de CBF.
    sc_mode = (
        config.self_collision_cbf_mode_override
        if config.self_collision_cbf_mode_override is not None
        else (scenario.self_collision_cbf_mode if config.enable_self_collision_cbf else "off")
    )
    ws_mode = (
        config.workspace_cbf_mode_override
        if config.workspace_cbf_mode_override is not None
        else (scenario.workspace_cbf_mode if config.enable_workspace_cbf else "off")
    )
    cy_mode = (
        config.cylinder_cbf_mode_override
        if config.cylinder_cbf_mode_override is not None
        else (scenario.cylinder_cbf_mode if config.enable_cylinder_cbf else "off")
    )
    cu_mode = (
        config.cube_cbf_mode_override
        if config.cube_cbf_mode_override is not None
        else (scenario.cube_cbf_mode if config.enable_cube_cbf else "off")
    )

    sc_excluded = tuple(str(p) for p in defaults["self_collision_excluded_pairs"])
    sc_safe_dist = float(defaults["self_collision_safe_distance"])
    sc_gain = float(defaults["self_collision_cbf_gain"])
    sc_tol = float(defaults["self_collision_distance_tolerance"])
    sc_max_iter = int(defaults["self_collision_distance_max_iterations"])

    cfg_distance_backend = (
        str(defaults.get("distance_backend", DEFAULT_DISTANCE_BACKEND))
        if config.distance_backend is None
        else str(config.distance_backend)
    )
    eff_cyl_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(defaults.get("cylinder_distance_backend", ""))
        if config.cylinder_distance_backend is None
        else str(config.cylinder_distance_backend),
    )
    eff_cube_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(defaults.get("cube_distance_backend", ""))
        if config.cube_distance_backend is None
        else str(config.cube_distance_backend),
    )
    eff_drop_backend = resolve_distance_backend(
        cfg_distance_backend,
        str(defaults.get("drop_box_distance_backend", ""))
        if config.drop_box_distance_backend is None
        else str(config.drop_box_distance_backend),
    )
    sc_distance_mode = (
        str(defaults.get("self_collision_distance_mode", DEFAULT_UAIBOT_DISTANCE_MODE))
        if config.self_collision_distance_mode is None
        else str(config.self_collision_distance_mode)
    ).strip().lower()
    uaibot_distance_cfg = UaibotDistanceConfig(
        mode=(
            str(defaults.get("uaibot_distance_mode", DEFAULT_UAIBOT_DISTANCE_MODE))
            if config.uaibot_distance_mode is None
            else str(config.uaibot_distance_mode)
        ),
        h=(
            float(defaults.get("uaibot_distance_h", DEFAULT_UAIBOT_DISTANCE_H))
            if config.uaibot_distance_h is None
            else float(config.uaibot_distance_h)
        ),
        eps=(
            float(defaults.get("uaibot_distance_eps", DEFAULT_UAIBOT_DISTANCE_EPS))
            if config.uaibot_distance_eps is None
            else float(config.uaibot_distance_eps)
        ),
        tolerance=(
            float(
                defaults.get(
                    "uaibot_distance_tolerance", DEFAULT_UAIBOT_DISTANCE_TOLERANCE
                )
            )
            if config.uaibot_distance_tolerance is None
            else float(config.uaibot_distance_tolerance)
        ),
        max_iterations=(
            int(
                defaults.get(
                    "uaibot_distance_max_iterations",
                    DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS,
                )
            )
            if config.uaibot_distance_max_iterations is None
            else int(config.uaibot_distance_max_iterations)
        ),
    )

    ws_bounds = tuple(float(v) for v in defaults["workspace_bounds"])
    ws_margin = float(defaults["workspace_safe_margin"])
    ws_gain = float(defaults["workspace_cbf_gain"])

    cy_gain = float(defaults["cylinder_cbf_gain"])
    cu_excluded = tuple(str(p) for p in scenario.cube_cbf_excluded_pairs)

    damping = float(defaults["damping"])
    max_cart_speed = velocity_profile.max_cartesian_speed
    max_joint_vel = velocity_profile.max_abs_joint_velocity
    max_sim_duration = velocity_profile.max_control_duration

    # Acumuladores de telemetria.
    cbf_acc = {
        "self_collision": _CbfFamilyAccumulator(sc_mode),
        "workspace": _CbfFamilyAccumulator(ws_mode),
        "cylinder": _CbfFamilyAccumulator(cy_mode),
        "cube": _CbfFamilyAccumulator(cu_mode),
    }

    qp_solve_count = 0
    qp_infeasible_count = 0
    qp_status_counts: dict[str, int] = {}
    qp_iterations_sum = 0
    qp_max_iterations = 0
    qp_max_bound_violation = 0.0
    qp_max_cbf_violation = 0.0
    qp_run_time_sum = 0.0
    qp_max_run_time = 0.0
    qp_over_yaml_limit_count = 0

    control_steps = 0
    joint_saturated_steps = 0
    cartesian_saturated_steps = 0
    max_abs_joint_vel_cmd = 0.0
    prev_controlling_qdot: np.ndarray | None = None
    prev_controlling_cbf_active = False
    dqdot_dt_samples: list[float] = []
    cbf_active_dqdot_dt_samples: list[float] = []
    dqdot_norm_sum = 0.0

    max_ori_err_rad = 0.0
    max_ori_err_transport_home_rad: float | None = None
    max_rot_vec_err_norm = 0.0

    wp_max_ori_err_rad: list[float] = [0.0, 0.0, 0.0]
    wp_start_time_s: list[float | None] = [0.0, None, None]
    wp_results: list[dict[str, Any]] = []

    wp_index = 0
    in_hold = False
    hold_start_s = 0.0
    sim_time_s = 0.0
    controller_approved = False
    abort_reason: str | None = None

    last_pos_err_m = float("nan")
    last_ori_err_rad = float("nan")
    last_task_err_norm = float("nan")

    current_gripper_width_m = float(gripper_open_width)
    initial_cube_z_m = float(cube_base[2])
    record_ts = bool(config.record_timeseries)
    timeseries_rows: list[dict[str, Any]] = []
    last_h_mm: dict[str, float | None] = {
        "self_collision": None,
        "workspace": None,
        "cylinder": None,
        "cube": None,
    }

    def _append_timeseries(
        *,
        phase: str,
        pos_err_m: float,
        ori_err_r: float,
        tcp_pos: np.ndarray,
        obs_cube_pos: np.ndarray,
        sc_obj: SelfCollisionCbfConstraints | None,
        ws_obj: WorkspaceBoundaryCbfConstraints | None,
        cy_obj: CylinderObstacleCbfConstraints | None,
        cu_obj: BoxObstacleCbfConstraints | None,
        qdot_norm_val: float,
        qp_status_val: str,
        dqdot_dt_norm_val: float | None = None,
        use_cached_h: bool = False,
    ) -> None:
        if not record_ts:
            return
        if not use_cached_h:
            last_h_mm["self_collision"] = (
                round(float(sc_obj.minimum_barrier * 1e3), 4)
                if sc_obj is not None
                else None
            )
            last_h_mm["workspace"] = (
                round(float(ws_obj.minimum_barrier * 1e3), 4)
                if ws_obj is not None
                else None
            )
            last_h_mm["cylinder"] = (
                round(float(cy_obj.minimum_barrier * 1e3), 4)
                if cy_obj is not None
                else None
            )
            last_h_mm["cube"] = (
                round(float(cu_obj.minimum_barrier * 1e3), 4)
                if cu_obj is not None
                else None
            )
        timeseries_rows.append(
            {
                "t_s": round(float(sim_time_s), 6),
                "waypoint_index": int(wp_index),
                "waypoint_name": WAYPOINT_NAMES[wp_index],
                "phase": phase,
                "pos_error_mm": round(float(pos_err_m * 1e3), 4),
                "ori_error_deg": round(float(math.degrees(ori_err_r)), 4),
                "tcp_z_mm": round(float(tcp_pos[2] * 1e3), 4),
                "cube_z_mm": round(float(obs_cube_pos[2] * 1e3), 4),
                "cube_elevation_mm": round(
                    float((obs_cube_pos[2] - initial_cube_z_m) * 1e3), 4
                ),
                "gripper_width_mm": round(float(current_gripper_width_m * 1e3), 2),
                "h_self_mm": last_h_mm["self_collision"],
                "h_workspace_mm": last_h_mm["workspace"],
                "h_cylinder_mm": last_h_mm["cylinder"],
                "h_cube_mm": last_h_mm["cube"],
                "qdot_norm": round(float(qdot_norm_val), 6),
                "dqdot_dt_norm_rad_s2": (
                    None
                    if dqdot_dt_norm_val is None
                    else round(float(dqdot_dt_norm_val), 6)
                ),
                "qp_status": str(qp_status_val),
            }
        )

    max_steps = int(math.ceil(max_sim_duration / dt)) + 200
    for _ in range(max_steps):
        try:
            state: KinematicState = kinematics.evaluate(q)
        except KinematicsError as error:
            abort_reason = f"kinematics_error: {error}"
            break

        position = np.asarray(state.position, dtype=float)
        if wp_index == 0:
            observed_cube_base = cube_base
            verification_phase = "approach"
        elif wp_index == 1:
            observed_cube_base = position
            verification_phase = "transport"
        else:
            observed_cube_base = released_cube_rest_base
            verification_phase = "post_release"
        cube_verifier.record(
            sim_time_s=sim_time_s,
            waypoint_index=wp_index,
            phase=verification_phase,
            cube_position_base=observed_cube_base,
            tcp_position_base=position,
            pose_source="kinematic_headless",
        )
        pos_error = waypoints[wp_index] - position
        pos_error_norm = float(np.linalg.norm(pos_error))
        is_home_wp = wp_index == 2
        if is_home_wp and home_ori_mode == "initial":
            active_target_orientation = initial_orientation
        else:
            active_target_orientation = target_orientation
        rot_err_vec = (
            rotation_error_log(
                state.orientation_matrix,
                active_target_orientation,
            )
            if ori_err_mode == "log"
            else rotation_error(
                state.orientation_matrix,
                active_target_orientation,
            )
        )
        rot_err_vec_norm = float(np.linalg.norm(rot_err_vec))
        ori_err_rad = geodesic_rotation_error_rad(
            state.orientation_matrix,
            active_target_orientation,
        )
        if is_home_wp and home_ori_mode == "position_only":
            task_error = pos_error
            active_jacobian = state.translational_jacobian
            active_gains = position_only_gains
        else:
            task_error = np.concatenate((pos_error, rot_err_vec))
            active_jacobian = state.geometric_jacobian
            active_gains = pose_task_gains
        task_error_norm = float(np.linalg.norm(task_error))

        last_pos_err_m = pos_error_norm
        last_ori_err_rad = ori_err_rad
        last_task_err_norm = task_error_norm

        if ori_err_rad > max_ori_err_rad:
            max_ori_err_rad = ori_err_rad
        if wp_index >= 1:
            if (
                max_ori_err_transport_home_rad is None
                or ori_err_rad > max_ori_err_transport_home_rad
            ):
                max_ori_err_transport_home_rad = ori_err_rad
        if ori_err_rad > wp_max_ori_err_rad[wp_index]:
            wp_max_ori_err_rad[wp_index] = ori_err_rad
        if rot_err_vec_norm > max_rot_vec_err_norm:
            max_rot_vec_err_norm = rot_err_vec_norm

        active_tol = velocity_profile.tolerance_for_waypoint(wp_index, 3)
        active_hold_abort_tol = velocity_profile.hold_abort_tolerance_for_waypoint(
            wp_index, 3
        )
        active_hold_dur = velocity_profile.hold_duration_for_waypoint(wp_index, 3)

        if in_hold:
            _append_timeseries(
                phase="hold",
                pos_err_m=pos_error_norm,
                ori_err_r=ori_err_rad,
                tcp_pos=position,
                obs_cube_pos=observed_cube_base,
                sc_obj=None,
                ws_obj=None,
                cy_obj=None,
                cu_obj=None,
                qdot_norm_val=0.0,
                qp_status_val="hold_zero",
                use_cached_h=True,
            )
            if task_error_norm > active_hold_abort_tol:
                abort_reason = (
                    f"hold_error: erro cresceu durante parada no waypoint {wp_index} "
                    f"({task_error_norm:.6f} > {active_hold_abort_tol:.6f})."
                )
                break
            hold_elapsed = sim_time_s - hold_start_s
            if active_hold_dur == 0.0 or hold_elapsed + 1e-12 >= active_hold_dur:
                if wp_index == 0:
                    current_gripper_width_m = float(gripper_grasp_width)
                    if onrobot_type == "rg2":
                        kinematics.set_gripper_width(gripper_grasp_width)
                elif wp_index == 1:
                    released_cube_rest_base = np.array(
                        (
                            float(position[0]),
                            float(position[1]),
                            DEFAULT_DROP_BOX_BASE_THICKNESS_M
                            + 0.5 * float(scenario.cube_size),
                        ),
                        dtype=float,
                    )
                    current_gripper_width_m = float(gripper_open_width)
                    if onrobot_type == "rg2":
                        kinematics.set_gripper_width(gripper_open_width)
                wp_start = wp_start_time_s[wp_index] or 0.0
                wp_results.append(
                    {
                        "waypoint_index": wp_index,
                        "name": WAYPOINT_NAMES[wp_index],
                        "reached": True,
                        "arrival_time_s": round(sim_time_s, 6),
                        "duration_s": round(sim_time_s - wp_start, 6),
                        "tolerance_m": active_tol,
                        "hold_duration_s": active_hold_dur,
                        "final_position_error_m": pos_error_norm,
                        "final_position_error_mm": pos_error_norm * 1e3,
                        "final_orientation_error_rad": ori_err_rad,
                        "final_orientation_error_deg": math.degrees(ori_err_rad),
                        "final_task_error_norm": task_error_norm,
                        "max_orientation_error_rad": wp_max_ori_err_rad[wp_index],
                        "max_orientation_error_deg": math.degrees(
                            wp_max_ori_err_rad[wp_index]
                        ),
                    }
                )
                in_hold = False
                if wp_index + 1 < 3:
                    wp_index += 1
                    wp_start_time_s[wp_index] = sim_time_s
                else:
                    controller_approved = True
                    break
            sim_time_s += dt
            continue

        # Avalia CBFs no passo de controle (igual a Phase.CONTROLLING).
        sc_cbf: SelfCollisionCbfConstraints | None = None
        ws_cbf: WorkspaceBoundaryCbfConstraints | None = None
        cy_cbf: CylinderObstacleCbfConstraints | None = None
        cu_cbf: BoxObstacleCbfConstraints | None = None

        try:
            if sc_mode != "off":
                sc_dist = kinematics.evaluate_self_collision(
                    q,
                    tolerance=sc_tol,
                    max_iterations=sc_max_iter,
                    excluded_pair_labels=sc_excluded,
                    distance_mode=sc_distance_mode,
                    h=(
                        uaibot_distance_cfg.h
                        if sc_distance_mode != "python"
                        else 0.0
                    ),
                    eps=(
                        uaibot_distance_cfg.eps
                        if sc_distance_mode != "python"
                        else 0.0
                    ),
                )
                sc_cbf = formulate_self_collision_cbf(
                    sc_dist,
                    safe_distance=sc_safe_dist,
                    gain=sc_gain,
                )
            if ws_mode != "off":
                ws_cbf = formulate_workspace_boundary_cbf(
                    state.position,
                    state.translational_jacobian,
                    bounds=ws_bounds,
                    safety_margin=ws_margin,
                    gain=ws_gain,
                )
            if cy_mode != "off":
                cy_dist = kinematics.evaluate_cylinder_obstacle(
                    q,
                    center_xy=cylinder_base_xy,
                    radius=float(scenario.cylinder_radius),
                    height=float(scenario.cylinder_height),
                    backend=eff_cyl_backend,
                    uaibot_config=uaibot_distance_cfg,
                    cache_key="cylinder",
                )
                cy_cbf = formulate_cylinder_obstacle_cbf(
                    cy_dist,
                    safe_distance=float(scenario.cylinder_safe_distance),
                    gain=cy_gain,
                )
            if cu_mode != "off":
                contact_allowed = (wp_index > 0) or (
                    pos_error_norm <= float(scenario.cube_cbf_contact_activation_distance)
                )
                if wp_index == 0:
                    cube_center = cube_base
                elif wp_index == 1:
                    cube_center = position
                else:
                    cube_center = released_cube_rest_base
                cu_dist = kinematics.evaluate_box_obstacle(
                    q,
                    center=cube_center,
                    size=(
                        float(scenario.cube_size),
                        float(scenario.cube_size),
                        float(scenario.cube_size),
                    ),
                    excluded_pair_labels=(cu_excluded if contact_allowed else ()),
                    backend=eff_cube_backend,
                    uaibot_config=uaibot_distance_cfg,
                    cache_key="cube",
                )
                cu_cbf = formulate_box_obstacle_cbf(
                    cu_dist,
                    safe_distance=float(scenario.cube_safe_distance),
                    gain=float(scenario.cube_cbf_gain),
                )
                if (
                    cu_mode == "enforce"
                    and not contact_allowed
                    and cu_cbf.minimum_distance < 0.0
                ):
                    raise BoxObstacleCbfError(
                        "Penetracao detectada nos volumes protegidos do cubo "
                        f"durante a aproximacao (d={cu_cbf.minimum_distance:.5f} m)."
                    )
        except (
            KinematicsError,
            SelfCollisionCbfError,
            WorkspaceBoundaryCbfError,
            CylinderObstacleCbfError,
            BoxObstacleCbfError,
        ) as error:
            abort_reason = f"cbf_error: {error}"
            break

        # Verifica chegada a tolerancia do waypoint.
        if task_error_norm <= active_tol:
            in_hold = True
            hold_start_s = sim_time_s
            prev_controlling_qdot = None
            prev_controlling_cbf_active = False
            # Atualiza h_min tambem no passo em que a tolerancia e atingida.
            if sc_cbf is not None:
                cbf_acc["self_collision"].update(
                    h_min_step=sc_cbf.minimum_barrier,
                    d_min_step=sc_cbf.minimum_distance,
                    label=sc_cbf.closest_pair,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if ws_cbf is not None:
                cbf_acc["workspace"].update(
                    h_min_step=ws_cbf.minimum_barrier,
                    d_min_step=ws_cbf.minimum_physical_distance,
                    label=ws_cbf.closest_boundary,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if cy_cbf is not None:
                cy_label = (
                    cy_cbf.pair_labels[int(np.argmin(cy_cbf.distances))]
                    if cy_cbf.count
                    else None
                )
                cbf_acc["cylinder"].update(
                    h_min_step=cy_cbf.minimum_barrier,
                    d_min_step=cy_cbf.minimum_distance,
                    label=cy_label,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if cu_cbf is not None:
                cu_label = (
                    cu_cbf.pair_labels[int(np.argmin(cu_cbf.distances))]
                    if cu_cbf.count
                    else None
                )
                cbf_acc["cube"].update(
                    h_min_step=cu_cbf.minimum_barrier,
                    d_min_step=cu_cbf.minimum_distance,
                    label=cu_label,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            _append_timeseries(
                phase="hold_enter",
                pos_err_m=pos_error_norm,
                ori_err_r=ori_err_rad,
                tcp_pos=position,
                obs_cube_pos=observed_cube_base,
                sc_obj=sc_cbf,
                ws_obj=ws_cbf,
                cy_obj=cy_cbf,
                cu_obj=cu_cbf,
                qdot_norm_val=0.0,
                qp_status_val="hold_zero",
            )
            sim_time_s += dt
            continue

        if sim_time_s + 1e-12 >= max_sim_duration:
            _append_timeseries(
                phase="timeout",
                pos_err_m=pos_error_norm,
                ori_err_r=ori_err_rad,
                tcp_pos=position,
                obs_cube_pos=observed_cube_base,
                sc_obj=sc_cbf,
                ws_obj=ws_cbf,
                cy_obj=cy_cbf,
                cu_obj=cu_cbf,
                qdot_norm_val=0.0,
                qp_status_val="timeout",
            )
            abort_reason = (
                f"simulated_timeout: tempo maximo {max_sim_duration:.1f} s excedido "
                f"no waypoint {wp_index} ({WAYPOINT_NAMES[wp_index]}), "
                f"pos_err={pos_error_norm * 1e3:.2f} mm, "
                f"ori_err={math.degrees(ori_err_rad):.2f} deg."
            )
            break

        # Monta restricoes CBF para o QP na mesma ordem de cartesian_position_test.py.
        cbf_blocks: list[tuple[str, Any]] = []
        if sc_mode == "enforce" and sc_cbf is not None:
            cbf_blocks.append(("self_collision", sc_cbf))
        if ws_mode == "enforce" and ws_cbf is not None:
            cbf_blocks.append(("workspace", ws_cbf))
        if cy_mode == "enforce" and cy_cbf is not None:
            cbf_blocks.append(("cylinder", cy_cbf))
        if cu_mode == "enforce" and cu_cbf is not None:
            cbf_blocks.append(("cube", cu_cbf))

        cbf_matrix = (
            np.vstack([block.matrix for _, block in cbf_blocks])
            if cbf_blocks
            else None
        )
        cbf_lower = (
            np.concatenate([block.lower_bound for _, block in cbf_blocks])
            if cbf_blocks
            else None
        )

        qp_solve_count += 1
        try:
            result = compute_qp_position_control(
                error=task_error,
                task_jacobian=active_jacobian,
                model_joint_names=model_joint_names,
                controller_joint_names=model_joint_names,
                gains=active_gains,
                damping=damping,
                max_cartesian_speed=max_cart_speed,
                max_angular_speed=effective_max_angular_speed,
                max_abs_joint_velocity=max_joint_vel,
                solver=solver,
                cbf_matrix=cbf_matrix,
                cbf_lower_bound=cbf_lower,
            )
        except (QpControlError, NominalControlError) as error:
            qp_infeasible_count += 1
            err_key = f"error: {error}"
            qp_status_counts[err_key] = qp_status_counts.get(err_key, 0) + 1
            abort_reason = f"qp_error: {error}"
            # Registra valores de barreira do passo em que o QP falhou.
            if sc_cbf is not None:
                cbf_acc["self_collision"].update(
                    h_min_step=sc_cbf.minimum_barrier,
                    d_min_step=sc_cbf.minimum_distance,
                    label=sc_cbf.closest_pair,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if ws_cbf is not None:
                cbf_acc["workspace"].update(
                    h_min_step=ws_cbf.minimum_barrier,
                    d_min_step=ws_cbf.minimum_physical_distance,
                    label=ws_cbf.closest_boundary,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if cy_cbf is not None:
                cy_label = (
                    cy_cbf.pair_labels[int(np.argmin(cy_cbf.distances))]
                    if cy_cbf.count
                    else None
                )
                cbf_acc["cylinder"].update(
                    h_min_step=cy_cbf.minimum_barrier,
                    d_min_step=cy_cbf.minimum_distance,
                    label=cy_label,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            if cu_cbf is not None:
                cu_label = (
                    cu_cbf.pair_labels[int(np.argmin(cu_cbf.distances))]
                    if cu_cbf.count
                    else None
                )
                cbf_acc["cube"].update(
                    h_min_step=cu_cbf.minimum_barrier,
                    d_min_step=cu_cbf.minimum_distance,
                    label=cu_label,
                    sim_time_s=sim_time_s,
                    active=False,
                )
            _append_timeseries(
                phase="qp_error",
                pos_err_m=pos_error_norm,
                ori_err_r=ori_err_rad,
                tcp_pos=position,
                obs_cube_pos=observed_cube_base,
                sc_obj=sc_cbf,
                ws_obj=ws_cbf,
                cy_obj=cy_cbf,
                cu_obj=cu_cbf,
                qdot_norm_val=0.0,
                qp_status_val=str(error),
            )
            break

        control_steps += 1
        diag = result.diagnostics
        qp_status_counts[diag.status] = qp_status_counts.get(diag.status, 0) + 1
        qp_iterations_sum += diag.iterations
        qp_max_iterations = max(qp_max_iterations, diag.iterations)
        qp_max_bound_violation = max(qp_max_bound_violation, diag.max_bound_violation)
        qp_max_cbf_violation = max(qp_max_cbf_violation, diag.max_cbf_violation)
        qp_run_time_sum += diag.run_time
        qp_max_run_time = max(qp_max_run_time, diag.run_time)
        if diag.run_time > yaml_qp_time_limit:
            qp_over_yaml_limit_count += 1

        if result.joint_constraint_active:
            joint_saturated_steps += 1
        if result.cartesian_saturated:
            cartesian_saturated_steps += 1
        qdot_vec = np.asarray(result.model_velocity, dtype=float)
        step_max_qdot = float(np.max(np.abs(qdot_vec)))
        if step_max_qdot > max_abs_joint_vel_cmd:
            max_abs_joint_vel_cmd = step_max_qdot

        active_cbf_indices = set(diag.active_cbf)
        family_active: dict[str, bool] = {
            "self_collision": False,
            "workspace": False,
            "cylinder": False,
            "cube": False,
        }
        offset = 0
        for family_name, block in cbf_blocks:
            family_active[family_name] = any(
                offset <= idx < offset + block.count for idx in active_cbf_indices
            )
            offset += block.count

        any_cbf_active = any(family_active.values())
        step_dqdot_dt_norm: float | None = None
        if prev_controlling_qdot is not None:
            dqdot_norm = float(np.linalg.norm(qdot_vec - prev_controlling_qdot))
            step_dqdot_dt_norm = dqdot_norm / dt
            dqdot_dt_samples.append(step_dqdot_dt_norm)
            dqdot_norm_sum += dqdot_norm
            if any_cbf_active or prev_controlling_cbf_active:
                cbf_active_dqdot_dt_samples.append(step_dqdot_dt_norm)
        prev_controlling_qdot = qdot_vec.copy()
        prev_controlling_cbf_active = any_cbf_active

        if sc_cbf is not None:
            cbf_acc["self_collision"].update(
                h_min_step=sc_cbf.minimum_barrier,
                d_min_step=sc_cbf.minimum_distance,
                label=sc_cbf.closest_pair,
                sim_time_s=sim_time_s,
                active=family_active["self_collision"],
            )
        if ws_cbf is not None:
            cbf_acc["workspace"].update(
                h_min_step=ws_cbf.minimum_barrier,
                d_min_step=ws_cbf.minimum_physical_distance,
                label=ws_cbf.closest_boundary,
                sim_time_s=sim_time_s,
                active=family_active["workspace"],
            )
        if cy_cbf is not None:
            cy_label = (
                cy_cbf.pair_labels[int(np.argmin(cy_cbf.distances))]
                if cy_cbf.count
                else None
            )
            cbf_acc["cylinder"].update(
                h_min_step=cy_cbf.minimum_barrier,
                d_min_step=cy_cbf.minimum_distance,
                label=cy_label,
                sim_time_s=sim_time_s,
                active=family_active["cylinder"],
            )
        if cu_cbf is not None:
            cu_label = (
                cu_cbf.pair_labels[int(np.argmin(cu_cbf.distances))]
                if cu_cbf.count
                else None
            )
            cbf_acc["cube"].update(
                h_min_step=cu_cbf.minimum_barrier,
                d_min_step=cu_cbf.minimum_distance,
                label=cu_label,
                sim_time_s=sim_time_s,
                active=family_active["cube"],
            )

        _append_timeseries(
            phase="controlling",
            pos_err_m=pos_error_norm,
            ori_err_r=ori_err_rad,
            tcp_pos=position,
            obs_cube_pos=observed_cube_base,
            sc_obj=sc_cbf,
            ws_obj=ws_cbf,
            cy_obj=cy_cbf,
            cu_obj=cu_cbf,
            qdot_norm_val=float(np.linalg.norm(qdot_vec)),
            dqdot_dt_norm_val=step_dqdot_dt_norm,
            qp_status_val=diag.status,
        )

        # Integra qdot para avancar q.
        q = q + qdot_vec * dt
        sim_time_s += dt

    # Preenche waypoints nao alcancados em caso de abort.
    while len(wp_results) < 3:
        idx = len(wp_results)
        is_active_wp = idx == wp_index
        wp_start = wp_start_time_s[idx]
        wp_results.append(
            {
                "waypoint_index": idx,
                "name": WAYPOINT_NAMES[idx],
                "reached": False,
                "arrival_time_s": None,
                "duration_s": (
                    round(sim_time_s - wp_start, 6)
                    if (is_active_wp and wp_start is not None)
                    else None
                ),
                "tolerance_m": velocity_profile.tolerance_for_waypoint(idx, 3),
                "hold_duration_s": velocity_profile.hold_duration_for_waypoint(idx, 3),
                "final_position_error_m": last_pos_err_m if is_active_wp else None,
                "final_position_error_mm": (
                    last_pos_err_m * 1e3 if is_active_wp else None
                ),
                "final_orientation_error_rad": (
                    last_ori_err_rad if is_active_wp else None
                ),
                "final_orientation_error_deg": (
                    math.degrees(last_ori_err_rad) if is_active_wp else None
                ),
                "final_task_error_norm": last_task_err_norm if is_active_wp else None,
                "max_orientation_error_rad": (
                    wp_max_ori_err_rad[idx] if wp_start is not None else None
                ),
                "max_orientation_error_deg": (
                    math.degrees(wp_max_ori_err_rad[idx])
                    if wp_start is not None
                    else None
                ),
            }
        )

    cube_verification_result = cube_verifier.evaluate()
    kinematic_approved = bool(controller_approved)
    if (
        effective_require_cube_verification
        and controller_approved
        and not cube_verification_result.passed
    ):
        controller_approved = False
        abort_reason = (
            f"cube_verification_failed: {cube_verification_result.summary_reason}"
        )

    cube_err_m = wp_results[0]["final_position_error_m"]
    drop_err_m = wp_results[1]["final_position_error_m"]
    home_err_m = wp_results[2]["final_position_error_m"]

    success = (
        controller_approved
        and wp_results[0]["reached"]
        and wp_results[1]["reached"]
        and wp_results[2]["reached"]
        and cube_err_m is not None
        and drop_err_m is not None
        and home_err_m is not None
        and cube_err_m <= config.target_position_success_threshold_m + 1e-12
        and drop_err_m <= config.target_position_success_threshold_m + 1e-12
        and home_err_m <= config.home_position_success_threshold_m + 1e-12
        and (
            (not effective_require_cube_verification)
            or cube_verification_result.passed
        )
    )

    wall_elapsed = time.perf_counter() - wall_start
    terminal_state = kinematics.evaluate(q)
    terminal_singular_values = [
        float(val)
        for val in np.linalg.svd(terminal_state.geometric_jacobian, compute_uv=False)
    ]
    terminal_manip = {
        key: (float(val) if math.isfinite(float(val)) else None)
        for key, val in evaluate_manipulability(
            terminal_state.geometric_jacobian
        ).items()
    }
    payload = {
        "scenario_id": scenario.scenario_id,
        "scenario_index": scenario.index,
        "category": scenario.category,
        "config_fingerprint": config_fingerprint,
        "position_gain": float(config.position_gain),
        "effective_position_gains": list(velocity_profile.effective_position_gains),
        "orientation_gains": list(orientation_gains),
        "effective_max_angular_speed_rad_s": effective_max_angular_speed,
        "manipulation_home_orientation_mode": home_ori_mode,
        "orientation_error_mode": ori_err_mode,
        "grasp_yaw_symmetry_pi": yaw_sym_pi,
        "effective_grasp_yaw_rad": effective_grasp_yaw,
        "grasp_yaw_flipped_pi": grasp_yaw_flipped_pi,
        "orientation_gains_coupled": velocity_profile.orientation_gains_coupled,
        "scenario_params": {
            "cube_position_scene": list(scenario.cube_position),
            "drop_position_scene": list(scenario.drop_position),
            "cylinder_position_scene": list(scenario.cylinder_position),
            "cylinder_height_m": scenario.cylinder_height,
            "cylinder_radius_m": scenario.cylinder_radius,
            "cylinder_safe_distance_m": scenario.cylinder_safe_distance,
            "cube_size_m": scenario.cube_size,
            "grasp_yaw_rad": scenario.manipulation_grasp_yaw,
            "release_height_m": scenario.manipulation_release_height,
            "home_height_m": scenario.manipulation_home_height,
            "object_frame": scenario.manipulation_object_frame,
        },
        "success": bool(success),
        "controller_approved": bool(controller_approved),
        "kinematic_approved": kinematic_approved,
        "require_cube_verification": effective_require_cube_verification,
        "cube_verification": cube_verification_result.to_dict(),
        "distance_backend": {
            "global": cfg_distance_backend.strip().lower(),
            "cylinder": eff_cyl_backend,
            "cube": eff_cube_backend,
            "drop_box": eff_drop_backend,
            "self_collision_distance_mode": sc_distance_mode,
            "uaibot_distance_mode": uaibot_distance_cfg.mode,
            "uaibot_distance_h": uaibot_distance_cfg.h,
            "uaibot_distance_eps": uaibot_distance_cfg.eps,
            "uaibot_distance_tolerance": uaibot_distance_cfg.tolerance,
            "uaibot_distance_max_iterations": uaibot_distance_cfg.max_iterations,
        },
        "abort_reason": abort_reason,
        "waypoints_reached": sum(1 for item in wp_results if item["reached"]),
        "total_simulated_time_s": round(sim_time_s, 6),
        "wall_time_s": round(wall_elapsed, 3),
        "control_steps": control_steps,
        "command_rate_hz": command_rate,
        "waypoints": wp_results,
        "final_errors": {
            "cube_position_error_mm": wp_results[0]["final_position_error_mm"],
            "drop_position_error_mm": wp_results[1]["final_position_error_mm"],
            "home_position_error_mm": wp_results[2]["final_position_error_mm"],
            "last_position_error_mm": last_pos_err_m * 1e3,
            "last_orientation_error_deg": math.degrees(last_ori_err_rad),
            "last_task_error_norm": last_task_err_norm,
        },
        "cbf": {
            family: acc.to_dict(control_steps) for family, acc in cbf_acc.items()
        },
        "qp": {
            "solve_count": qp_solve_count,
            "infeasible_or_error_count": qp_infeasible_count,
            "status_counts": qp_status_counts,
            "mean_iterations": (
                float(qp_iterations_sum / control_steps) if control_steps > 0 else 0.0
            ),
            "max_iterations": qp_max_iterations,
            "max_bound_violation": qp_max_bound_violation,
            "max_cbf_violation": qp_max_cbf_violation,
            "qp_time_limit_s": effective_qp_time_limit,
            "yaml_qp_time_limit_s": yaml_qp_time_limit,
            "mean_run_time_ms": (
                float(1e3 * qp_run_time_sum / control_steps)
                if control_steps > 0
                else 0.0
            ),
            "max_run_time_ms": 1e3 * qp_max_run_time,
            "over_yaml_time_limit_count": qp_over_yaml_limit_count,
        },
        "joint_saturation": {
            "joint_limit_rad_s": max_joint_vel,
            "max_abs_joint_velocity_rad_s": max_abs_joint_vel_cmd,
            "saturated_steps": joint_saturated_steps,
            "saturated_fraction": (
                float(joint_saturated_steps / control_steps)
                if control_steps > 0
                else 0.0
            ),
            "cartesian_speed_limit_m_s": max_cart_speed,
            "cartesian_saturated_steps": cartesian_saturated_steps,
            "cartesian_saturated_fraction": (
                float(cartesian_saturated_steps / control_steps)
                if control_steps > 0
                else 0.0
            ),
        },
        "orientation_error": {
            "max_geodesic_rad": max_ori_err_rad,
            "max_geodesic_deg": math.degrees(max_ori_err_rad),
            "max_after_cube_rad": max_ori_err_transport_home_rad,
            "max_after_cube_deg": (
                None
                if max_ori_err_transport_home_rad is None
                else math.degrees(max_ori_err_transport_home_rad)
            ),
            "max_rotation_error_vec_norm": max_rot_vec_err_norm,
        },
        "command_regularity": {
            "samples": len(dqdot_dt_samples),
            "mean_dqdot_dt_rad_s2": (
                float(np.mean(dqdot_dt_samples)) if dqdot_dt_samples else None
            ),
            "rms_dqdot_dt_rad_s2": (
                float(np.sqrt(np.mean(np.square(dqdot_dt_samples))))
                if dqdot_dt_samples
                else None
            ),
            "p95_dqdot_dt_rad_s2": (
                float(np.percentile(dqdot_dt_samples, 95))
                if dqdot_dt_samples
                else None
            ),
            "max_dqdot_dt_rad_s2": (
                float(np.max(dqdot_dt_samples)) if dqdot_dt_samples else None
            ),
            "total_variation_qdot_rad_s": float(dqdot_norm_sum),
            "cbf_active_samples": len(cbf_active_dqdot_dt_samples),
            "cbf_active_mean_dqdot_dt_rad_s2": (
                float(np.mean(cbf_active_dqdot_dt_samples))
                if cbf_active_dqdot_dt_samples
                else None
            ),
            "cbf_active_p95_dqdot_dt_rad_s2": (
                float(np.percentile(cbf_active_dqdot_dt_samples, 95))
                if cbf_active_dqdot_dt_samples
                else None
            ),
            "cbf_active_max_dqdot_dt_rad_s2": (
                float(np.max(cbf_active_dqdot_dt_samples))
                if cbf_active_dqdot_dt_samples
                else None
            ),
        },
        "terminal_kinematics": {
            "q_rad": [float(val) for val in q],
            "position_base_m": [float(val) for val in terminal_state.position],
            "jacobian_singular_values": terminal_singular_values,
            "manipulability": terminal_manip,
        },
    }
    if record_ts:
        payload["timeseries"] = timeseries_rows
    return payload


def run_headless_batch(
    configs: Sequence[HeadlessRunConfig],
    *,
    max_workers: int = 1,
    on_scenario_complete: Callable[[int, HeadlessRunConfig, dict[str, Any]], None]
    | None = None,
) -> list[dict[str, Any]]:
    """Executa uma lista de configuracoes headless com callback incremental por cenario."""

    if not configs:
        return []
    workers = max(1, min(int(max_workers), len(configs)))
    results: list[dict[str, Any] | None] = [None] * len(configs)
    if workers == 1:
        for idx, cfg in enumerate(configs):
            result = run_headless_scenario(cfg)
            results[idx] = result
            if on_scenario_complete is not None:
                on_scenario_complete(idx, cfg, result)
        return [item for item in results if item is not None]

    with ProcessPoolExecutor(max_workers=workers) as executor:
        future_to_index = {
            executor.submit(run_headless_scenario, cfg): idx
            for idx, cfg in enumerate(configs)
        }
        for future in as_completed(future_to_index):
            idx = future_to_index[future]
            result = future.result()
            results[idx] = result
            if on_scenario_complete is not None:
                on_scenario_complete(idx, configs[idx], result)
    return [item for item in results if item is not None]


def _summarize_command_regularity(
    results: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Agrega metricas de regularidade ||Delta qdot||/Delta t de um lote."""

    regs = [
        item["command_regularity"]
        for item in results
        if isinstance(item.get("command_regularity"), Mapping)
    ]
    means = [
        float(r["mean_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("mean_dqdot_dt_rad_s2") is not None
    ]
    rmss = [
        float(r["rms_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("rms_dqdot_dt_rad_s2") is not None
    ]
    p95s = [
        float(r["p95_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("p95_dqdot_dt_rad_s2") is not None
    ]
    maxs = [
        float(r["max_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("max_dqdot_dt_rad_s2") is not None
    ]
    tvs = [
        float(r["total_variation_qdot_rad_s"])
        for r in regs
        if r.get("total_variation_qdot_rad_s") is not None
    ]
    cbf_means = [
        float(r["cbf_active_mean_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("cbf_active_mean_dqdot_dt_rad_s2") is not None
    ]
    cbf_p95s = [
        float(r["cbf_active_p95_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("cbf_active_p95_dqdot_dt_rad_s2") is not None
    ]
    cbf_maxs = [
        float(r["cbf_active_max_dqdot_dt_rad_s2"])
        for r in regs
        if r.get("cbf_active_max_dqdot_dt_rad_s2") is not None
    ]
    return {
        "runs_with_samples": len(means),
        "total_samples": sum(int(r.get("samples", 0)) for r in regs),
        "mean_dqdot_dt_rad_s2": float(np.mean(means)) if means else None,
        "mean_rms_dqdot_dt_rad_s2": float(np.mean(rmss)) if rmss else None,
        "mean_p95_dqdot_dt_rad_s2": float(np.mean(p95s)) if p95s else None,
        "max_dqdot_dt_rad_s2": max(maxs) if maxs else None,
        "mean_total_variation_qdot_rad_s": float(np.mean(tvs)) if tvs else None,
        "cbf_active_total_samples": sum(
            int(r.get("cbf_active_samples", 0)) for r in regs
        ),
        "cbf_active_mean_dqdot_dt_rad_s2": (
            float(np.mean(cbf_means)) if cbf_means else None
        ),
        "cbf_active_mean_p95_dqdot_dt_rad_s2": (
            float(np.mean(cbf_p95s)) if cbf_p95s else None
        ),
        "cbf_active_max_dqdot_dt_rad_s2": max(cbf_maxs) if cbf_maxs else None,
    }


def summarize_batch(
    results: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Agrega estatisticas resumidas de um lote de execucoes headless."""

    total = len(results)
    succeeded = [item for item in results if item.get("success")]
    kin_approved = [item for item in results if item.get("kinematic_approved")]
    failed = [item for item in results if not item.get("success")]
    sim_times_success = [
        float(item["total_simulated_time_s"]) for item in succeeded
    ]
    sim_times_kin = [
        float(item["total_simulated_time_s"]) for item in kin_approved
    ]
    cbf_families = ("self_collision", "workspace", "cylinder", "cube")
    global_cbf_h_min: dict[str, float | None] = {}
    for family in cbf_families:
        values = [
            float(item["cbf"][family]["h_min_m"])
            for item in results
            if item.get("cbf", {}).get(family, {}).get("h_min_m") is not None
        ]
        global_cbf_h_min[family] = min(values) if values else None

    return {
        "total_runs": total,
        "success_count": len(succeeded),
        "kinematic_approved_count": len(kin_approved),
        "failure_count": len(failed),
        "success_rate": float(len(succeeded) / total) if total else 0.0,
        "mean_simulated_time_success_s": (
            float(np.mean(sim_times_success)) if sim_times_success else None
        ),
        "min_simulated_time_success_s": (
            min(sim_times_success) if sim_times_success else None
        ),
        "max_simulated_time_success_s": (
            max(sim_times_success) if sim_times_success else None
        ),
        "mean_simulated_time_kinematic_s": (
            float(np.mean(sim_times_kin)) if sim_times_kin else None
        ),
        "total_qp_infeasible_or_error_count": sum(
            int(item["qp"]["infeasible_or_error_count"]) for item in results
        ),
        "cube_verification_pass_count": sum(
            1
            for item in results
            if item.get("cube_verification", {}).get("passed") is True
        ),
        "global_cbf_h_min_m": global_cbf_h_min,
        "command_regularity": _summarize_command_regularity(results),
        "failed_runs": [
            {
                "scenario_id": item["scenario_id"],
                "position_gain": item["position_gain"],
                "waypoints_reached": item["waypoints_reached"],
                "abort_reason": item["abort_reason"],
            }
            for item in failed
        ],
    }
