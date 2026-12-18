"""Gerador deterministico e validado de cenarios de manipulacao para robustez.

Modulo Python puro (sem dependencia de ROS ou Gazebo) para construir, validar
e selecionar cenarios de manipulacao pick-and-place no mesmo formato dos
launchers ``manipulation_scenario_01/02/03.launch.py``.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import sys
from typing import Mapping, Sequence

from ur_cbf_control.task_frames import get_task_frame_spec


class ScenarioValidationError(ValueError):
    """Indica combinacao invalida de parametros em um cenario de manipulacao."""


class ScenarioReachabilityError(ScenarioValidationError):
    """Indica alvo fisicamente fora do alcance geometrico do manipulador.

    Separa explicitamente cenarios geometricamente inviaveis de falhas de
    controle ou bloqueios por CBF durante a execucao.
    """


@dataclass(frozen=True)
class VerticalReachGeometry:
    """Parametros DH e ferramenta para validacao analitica de alcance vertical.

    Para um manipulador UR com garra axial apontando para o piso (``z_tcp = -z``):
    - ``d6 + eef_z`` desloca o centro do punho ``wrist_2`` verticalmente para cima;
    - ``d4`` e o offset lateral perpendicular ao plano do braco;
    - ``d5`` atua horizontalmente no plano do braco (nos dois ramos de ``wrist_2``);
    - a distancia do ombro (``z = d1``) ate ``wrist_1`` deve pertencer a
      ``[|a2 - a3| + margin, a2 + a3 - margin]``.
    """

    d1_m: float
    a2_m: float
    a3_m: float
    d4_m: float
    d5_m: float
    d6_m: float
    eef_z_m: float
    min_reach_margin_m: float = 0.005
    label: str = "custom"

    def vertical_clearance_m(self, point_base: Sequence[float]) -> float:
        """Retorna folga assinada (m) ate a envolvente de alcance vertical.

        Valores ``>= min_reach_margin_m`` garantem existencia de solucao IK
        vertical afastada da singularidade de cotovelo esticado/recolhido;
        valores negativos indicam ponto fisicamente inalcancavel com garra vertical.
        """

        x_val, y_val, z_val = (
            float(point_base[0]),
            float(point_base[1]),
            float(point_base[2]),
        )
        radial = math.hypot(x_val, y_val)
        if radial < self.d4_m:
            return -(self.d4_m - radial)
        r_planar = math.sqrt(max(0.0, radial * radial - self.d4_m * self.d4_m))
        dz = z_val + (self.d6_m + self.eef_z_m) - self.d1_m
        l_max = self.a2_m + self.a3_m
        l_min = abs(self.a2_m - self.a3_m)
        clearances = []
        for sign in (+1.0, -1.0):
            dist = math.hypot(r_planar - sign * self.d5_m, dz)
            clearances.append(min(l_max - dist, dist - l_min))
        return max(clearances)

    def spherical_clearance_m(self, point_base: Sequence[float]) -> float:
        """Retorna folga assinada (m) ate o alcance esferico 3D (orientacao livre)."""

        x_val, y_val, z_val = (
            float(point_base[0]),
            float(point_base[1]),
            float(point_base[2]),
        )
        max_3d_reach = self.a2_m + self.a3_m + self.d5_m + self.d6_m + self.eef_z_m
        dist = math.sqrt(x_val * x_val + y_val * y_val + (z_val - self.d1_m) ** 2)
        return max_3d_reach - dist


# Parametros DH oficiais (Universal_Robots_ROS2_Description) por modelo.
_UR_DH_REACH_PARAMS: dict[str, tuple[float, float, float, float, float, float]] = {
    "ur3e": (0.15185, 0.24355, 0.21320, 0.13105, 0.08535, 0.09210),
    "ur5e": (0.16250, 0.42500, 0.39220, 0.13330, 0.09970, 0.09960),
    "ur10e": (0.18070, 0.61270, 0.57155, 0.17415, 0.11985, 0.11655),
}


def get_vertical_reach_geometry(
    ur_type: str = "ur3e",
    onrobot_type: str = "rg2",
    *,
    min_reach_margin_m: float = 0.005,
) -> VerticalReachGeometry:
    """Constroi a geometria de alcance vertical para um par ``(ur_type, onrobot_type)``."""

    normalized_ur = str(ur_type).strip().lower()
    if normalized_ur not in _UR_DH_REACH_PARAMS:
        supported = ", ".join(sorted(_UR_DH_REACH_PARAMS))
        raise ScenarioValidationError(
            f"Modelo {ur_type!r} sem parametros de alcance vertical cadastrados; "
            f"suportados: {supported}."
        )
    task_frame = get_task_frame_spec(onrobot_type)
    d1, a2, a3, d4, d5, d6 = _UR_DH_REACH_PARAMS[normalized_ur]
    return VerticalReachGeometry(
        d1_m=d1,
        a2_m=a2,
        a3_m=a3,
        d4_m=d4,
        d5_m=d5,
        d6_m=d6,
        eef_z_m=float(task_frame.eef_offset_xyz[2]),
        min_reach_margin_m=float(min_reach_margin_m),
        label=f"{normalized_ur}_{onrobot_type}",
    )


@dataclass(frozen=True)
class ScenarioReachabilityReport:
    """Diagnostico geometrico de alcancabilidade de cubo, deposito e HOME."""

    geometry_label: str
    feasible: bool
    min_reach_margin_m: float
    cube_vertical_clearance_m: float
    drop_vertical_clearance_m: float
    home_clearance_m: float | None
    home_orientation_mode: str
    reasons: tuple[str, ...]

    def to_dict(self) -> dict[str, object]:
        return {
            "geometry": self.geometry_label,
            "feasible": self.feasible,
            "min_reach_margin_m": self.min_reach_margin_m,
            "cube_vertical_clearance_mm": round(self.cube_vertical_clearance_m * 1e3, 3),
            "drop_vertical_clearance_mm": round(self.drop_vertical_clearance_m * 1e3, 3),
            "home_clearance_mm": (
                None
                if self.home_clearance_m is None
                else round(self.home_clearance_m * 1e3, 3)
            ),
            "home_orientation_mode": self.home_orientation_mode,
            "reasons": list(self.reasons),
        }


DEFAULT_WORKSPACE_BOUNDS = (-0.45, 0.45, -0.55, 0.55, 0.02, 0.90)
DEFAULT_WORKSPACE_SAFE_MARGIN = 0.05
DEFAULT_CUBE_CBF_EXCLUDED_PAIRS = (
    "link_5_obj_4",
    "link_5_obj_5",
    "link_5_obj_6",
    "link_5_obj_7",
)

# Grade padrao deterministica (todas as combinacoes geometricamente validas).
DEFAULT_GRID_CUBE_XY: tuple[tuple[float, float], ...] = (
    (-0.35, 0.00),
    (-0.28, -0.20),
    (-0.15, 0.28),
    (0.26, 0.20),
)
DEFAULT_GRID_CYLINDER_HEIGHTS: tuple[float, ...] = (0.12, 0.18, 0.24)
DEFAULT_GRID_GRASP_YAWS: tuple[float, ...] = (0.0, math.pi / 2.0)
DEFAULT_GRID_DROP_XY: tuple[tuple[float, float], ...] = (
    (-0.32, 0.20),
    (0.16, -0.27),
)


@dataclass(frozen=True)
class EdgeCaseSpec:
    """Definicao de um caso de borda do workspace ou alcance."""

    tag: str
    cube_xy: tuple[float, float]
    cylinder_height: float
    grasp_yaw: float
    drop_xy: tuple[float, float]


DEFAULT_WORKSPACE_EDGE_CASES: tuple[EdgeCaseSpec, ...] = (
    EdgeCaseSpec(
        tag="edge_xmin",
        cube_xy=(-0.39, -0.05),
        cylinder_height=0.15,
        grasp_yaw=0.0,
        drop_xy=(-0.35, 0.22),
    ),
    EdgeCaseSpec(
        tag="edge_xmax",
        cube_xy=(0.39, 0.05),
        cylinder_height=0.20,
        grasp_yaw=math.pi / 2.0,
        drop_xy=(0.34, -0.22),
    ),
    EdgeCaseSpec(
        tag="edge_ymax_reach",
        cube_xy=(-0.10, 0.42),
        cylinder_height=0.22,
        grasp_yaw=0.0,
        drop_xy=(0.12, -0.40),
    ),
    EdgeCaseSpec(
        tag="edge_ymin_low",
        cube_xy=(0.10, -0.42),
        cylinder_height=0.10,
        grasp_yaw=math.pi / 2.0,
        drop_xy=(-0.38, 0.16),
    ),
    EdgeCaseSpec(
        tag="edge_inner_high_table",
        cube_xy=(-0.19, 0.08),
        cylinder_height=0.27,
        grasp_yaw=math.pi / 2.0,
        drop_xy=(0.38, -0.14),
    ),
    EdgeCaseSpec(
        tag="edge_outer_low_table",
        cube_xy=(-0.38, -0.20),
        cylinder_height=0.07,
        grasp_yaw=0.0,
        drop_xy=(0.36, 0.24),
    ),
)


@dataclass(frozen=True)
class ScenarioValidationLimits:
    """Limites geometricos parametrizaveis para validacao de cenarios.

    Os valores padrao correspondem ao envelope configurado em
    ``cartesian_position.yaml`` e a geometria de referencia UR3e + RG2, mas
    podem ser sobrescritos para outros manipuladores ou cenas.
    """

    workspace_bounds: tuple[float, float, float, float, float, float] = (
        DEFAULT_WORKSPACE_BOUNDS
    )
    workspace_safe_margin: float = DEFAULT_WORKSPACE_SAFE_MARGIN
    min_radial_distance: float = 0.18
    max_radial_distance: float = 0.45
    min_table_height: float = 0.05
    max_table_height: float = 0.28
    min_drop_clearance: float = 0.01
    cube_size: float = 0.04
    cylinder_radius: float = 0.08
    cylinder_safe_distance: float = 0.01
    drop_box_size: tuple[float, float, float] = (0.08, 0.08, 0.04)
    drop_box_center_z: float = 0.02
    manipulation_release_height: float = 0.08
    manipulation_home_height: float = 0.30
    object_frame: str = "base_link"
    height_tolerance: float = 1e-6
    vertical_reach_geometry: VerticalReachGeometry | None = None
    home_position_base: tuple[float, float, float] | None = None
    home_orientation_mode: str = "position_only"


@dataclass(frozen=True)
class ManipulationScenario:
    """Especificacao imutavel de um cenario da matriz de robustez."""

    index: int
    scenario_id: str
    category: str
    cube_position: tuple[float, float, float]
    drop_position: tuple[float, float]
    cylinder_position: tuple[float, float]
    cylinder_radius: float
    cylinder_height: float
    cylinder_safe_distance: float
    cube_size: float
    manipulation_grasp_yaw: float
    manipulation_object_frame: str = "base_link"
    manipulation_home_mode: str = "initial"
    manipulation_home_height: float = 0.30
    manipulation_release_height: float = 0.08
    trajectory_profile: str = "challenging"
    task_control_mode: str = "pose"
    orientation_target_mode: str = "vertical_yaw"
    self_collision_cbf_mode: str = "enforce"
    workspace_cbf_mode: str = "enforce"
    cylinder_cbf_mode: str = "enforce"
    cube_cbf_mode: str = "enforce"
    cube_safe_distance: float = 0.005
    cube_cbf_gain: float = 5.0
    cube_cbf_contact_activation_distance: float = 0.03
    cube_cbf_excluded_pairs: tuple[str, ...] = DEFAULT_CUBE_CBF_EXCLUDED_PAIRS
    cube_witness_mode: str = "closest"

    def to_control_launch_arguments(
        self,
        extra_arguments: Mapping[str, str] | None = None,
    ) -> dict[str, str]:
        """Converte o cenario para launch arguments de ``cartesian_position.launch.py``."""

        arguments = {
            "execute_test": "true",
            "task_type": "manipulation",
            "trajectory_profile": self.trajectory_profile,
            "task_control_mode": self.task_control_mode,
            "orientation_target_mode": self.orientation_target_mode,
            "manipulation_grasp_yaw": _format_float(self.manipulation_grasp_yaw),
            "manipulation_home_mode": self.manipulation_home_mode,
            "manipulation_home_height": _format_float(self.manipulation_home_height),
            "manipulation_object_frame": self.manipulation_object_frame,
            "cube_position": _format_float_list(self.cube_position),
            "drop_position": _format_float_list(self.drop_position),
            "cylinder_position": _format_float_list(self.cylinder_position),
            "cylinder_radius": _format_float(self.cylinder_radius),
            "cylinder_height": _format_float(self.cylinder_height),
            "cylinder_safe_distance": _format_float(self.cylinder_safe_distance),
            "cube_size": _format_float(self.cube_size),
            "cube_cbf_mode": self.cube_cbf_mode,
            "cube_safe_distance": _format_float(self.cube_safe_distance),
            "cube_cbf_gain": _format_float(self.cube_cbf_gain),
            "cube_cbf_contact_activation_distance": _format_float(
                self.cube_cbf_contact_activation_distance
            ),
            "cube_cbf_excluded_pairs": repr(list(self.cube_cbf_excluded_pairs)),
            "cube_witness_mode": self.cube_witness_mode,
            "self_collision_cbf_mode": self.self_collision_cbf_mode,
            "workspace_cbf_mode": self.workspace_cbf_mode,
            "cylinder_cbf_mode": self.cylinder_cbf_mode,
            "experiment_id": self.scenario_id,
        }
        if extra_arguments:
            for key, value in extra_arguments.items():
                arguments[str(key)] = str(value)
        return arguments

    def to_simulation_launch_arguments(self) -> dict[str, str]:
        """Converte o cenario para launch arguments de ``simulation.launch.py``."""

        return {
            "table_x": _format_float(self.cylinder_position[0]),
            "table_y": _format_float(self.cylinder_position[1]),
            "table_radius": _format_float(self.cylinder_radius),
            "table_height": _format_float(self.cylinder_height),
            "cube_x": _format_float(self.cube_position[0]),
            "cube_y": _format_float(self.cube_position[1]),
            "cube_size": _format_float(self.cube_size),
            "drop_x": _format_float(self.drop_position[0]),
            "drop_y": _format_float(self.drop_position[1]),
            "show_cbf_volumes": "true",
            "show_cbf_volumes_gazebo": "false",
        }

    def to_dict(self) -> dict[str, object]:
        """Retorna representacao JSON-serializavel do cenario."""

        return {
            "index": self.index,
            "scenario_id": self.scenario_id,
            "category": self.category,
            "cube_position": list(self.cube_position),
            "drop_position": list(self.drop_position),
            "cylinder_position": list(self.cylinder_position),
            "cylinder_radius": self.cylinder_radius,
            "cylinder_height": self.cylinder_height,
            "cylinder_safe_distance": self.cylinder_safe_distance,
            "cube_size": self.cube_size,
            "manipulation_grasp_yaw": self.manipulation_grasp_yaw,
            "manipulation_object_frame": self.manipulation_object_frame,
            "manipulation_home_mode": self.manipulation_home_mode,
            "manipulation_home_height": self.manipulation_home_height,
            "manipulation_release_height": self.manipulation_release_height,
            "trajectory_profile": self.trajectory_profile,
            "control_launch_arguments": self.to_control_launch_arguments(),
            "simulation_launch_arguments": self.to_simulation_launch_arguments(),
        }


def _format_float(value: float) -> str:
    rounded = round(float(value), 6)
    if rounded == 0.0:
        rounded = 0.0
    return f"{rounded:.6f}".rstrip("0").rstrip(".") if "." in f"{rounded:.6f}" else str(rounded)


def _format_float_list(values: Sequence[float]) -> str:
    return "[" + ", ".join(_format_float(value) for value in values) + "]"


def _format_coord_tag(value: float) -> str:
    sign = "m" if value < -1e-9 else "p"
    millimeters = int(round(abs(value) * 1000.0))
    return f"{sign}{millimeters:03d}"


def _format_yaw_tag(yaw_rad: float) -> str:
    degrees = int(round(math.degrees(yaw_rad)))
    sign = "m" if degrees < 0 else "p"
    return f"yaw{sign}{abs(degrees):03d}"


def _scene_to_base_xyz(
    point_xyz: Sequence[float],
    object_frame: str,
) -> tuple[float, float, float]:
    x_val, y_val, z_val = (float(point_xyz[0]), float(point_xyz[1]), float(point_xyz[2]))
    if object_frame == "base_link":
        return (-x_val, -y_val, z_val)
    return (x_val, y_val, z_val)


def _validate_limits(limits: ScenarioValidationLimits) -> None:
    if limits.object_frame not in {"base_link", "base"}:
        raise ScenarioValidationError(
            "object_frame deve ser 'base_link' ou 'base'."
        )
    if len(limits.workspace_bounds) != 6 or not all(
        math.isfinite(value) for value in limits.workspace_bounds
    ):
        raise ScenarioValidationError(
            "workspace_bounds deve conter seis valores finitos "
            "[xmin, xmax, ymin, ymax, zmin, zmax]."
        )
    xmin, xmax, ymin, ymax, zmin, zmax = limits.workspace_bounds
    if xmin >= xmax or ymin >= ymax or zmin >= zmax:
        raise ScenarioValidationError(
            "Cada limite inferior de workspace_bounds deve ser menor que o superior."
        )
    if not math.isfinite(limits.workspace_safe_margin) or limits.workspace_safe_margin < 0.0:
        raise ScenarioValidationError(
            "workspace_safe_margin deve ser finito e nao negativo."
        )
    margin = limits.workspace_safe_margin
    if (
        xmax - xmin <= 2.0 * margin
        or ymax - ymin <= 2.0 * margin
        or zmax - zmin <= 2.0 * margin
    ):
        raise ScenarioValidationError(
            "workspace_safe_margin excede a abertura disponivel em workspace_bounds."
        )
    for label, value in (
        ("min_radial_distance", limits.min_radial_distance),
        ("max_radial_distance", limits.max_radial_distance),
        ("min_table_height", limits.min_table_height),
        ("max_table_height", limits.max_table_height),
        ("cube_size", limits.cube_size),
        ("cylinder_radius", limits.cylinder_radius),
        ("manipulation_release_height", limits.manipulation_release_height),
        ("manipulation_home_height", limits.manipulation_home_height),
    ):
        if not math.isfinite(value) or value <= 0.0:
            raise ScenarioValidationError(f"{label} deve ser finito e positivo.")
    if limits.min_radial_distance >= limits.max_radial_distance:
        raise ScenarioValidationError(
            "min_radial_distance deve ser menor que max_radial_distance."
        )
    if limits.min_table_height > limits.max_table_height:
        raise ScenarioValidationError(
            "min_table_height nao pode exceder max_table_height."
        )
    if not math.isfinite(limits.cylinder_safe_distance) or limits.cylinder_safe_distance < 0.0:
        raise ScenarioValidationError(
            "cylinder_safe_distance deve ser finito e nao negativo."
        )
    if not math.isfinite(limits.min_drop_clearance) or limits.min_drop_clearance < 0.0:
        raise ScenarioValidationError(
            "min_drop_clearance deve ser finito e nao negativo."
        )
    if len(limits.drop_box_size) != 3 or not all(
        math.isfinite(value) and value > 0.0 for value in limits.drop_box_size
    ):
        raise ScenarioValidationError(
            "drop_box_size deve conter tres dimensoes finitas e positivas."
        )
    if not math.isfinite(limits.drop_box_center_z):
        raise ScenarioValidationError("drop_box_center_z deve ser finito.")


def _check_inside_workspace(
    point_base: tuple[float, float, float],
    *,
    label: str,
    bounds: tuple[float, float, float, float, float, float],
    margin: float,
) -> None:
    xmin, xmax, ymin, ymax, zmin, zmax = bounds
    axes = (
        ("x", point_base[0], xmin + margin, xmax - margin),
        ("y", point_base[1], ymin + margin, ymax - margin),
        ("z", point_base[2], zmin + margin, zmax - margin),
    )
    eps = 1e-9
    for axis, coord, low, high in axes:
        if coord < low - eps or coord > high + eps:
            raise ScenarioValidationError(
                f"{label} fora do workspace com margem no eixo {axis}: "
                f"{coord:.4f} m nao pertence a [{low:.4f}, {high:.4f}] m "
                f"(bounds={list(bounds)}, margin={margin:.4f} m)."
            )


def _check_radial_reach(
    point_base: tuple[float, float, float],
    *,
    label: str,
    min_radius: float,
    max_radius: float,
) -> None:
    radius = math.hypot(point_base[0], point_base[1])
    eps = 1e-9
    if radius < min_radius - eps or radius > max_radius + eps:
        raise ScenarioValidationError(
            f"{label} fora do alcance radial permitido: r={radius:.4f} m "
            f"(esperado [{min_radius:.4f}, {max_radius:.4f}] m)."
        )


def validate_manipulation_scenario(
    scenario: ManipulationScenario,
    limits: ScenarioValidationLimits = ScenarioValidationLimits(),
) -> None:
    """Valida coerencia geometrica, workspace e alcancabilidade de um cenario."""

    _validate_limits(limits)

    if not scenario.scenario_id.strip():
        raise ScenarioValidationError("scenario_id nao pode ser vazio.")
    if scenario.manipulation_object_frame not in {"base_link", "base"}:
        raise ScenarioValidationError(
            "manipulation_object_frame deve ser 'base_link' ou 'base'."
        )
    if len(scenario.cube_position) != 3 or not all(
        math.isfinite(value) for value in scenario.cube_position
    ):
        raise ScenarioValidationError(
            "cube_position deve conter tres coordenadas finitas."
        )
    if len(scenario.drop_position) != 2 or not all(
        math.isfinite(value) for value in scenario.drop_position
    ):
        raise ScenarioValidationError(
            "drop_position deve conter duas coordenadas finitas [x, y]."
        )
    if len(scenario.cylinder_position) != 2 or not all(
        math.isfinite(value) for value in scenario.cylinder_position
    ):
        raise ScenarioValidationError(
            "cylinder_position deve conter duas coordenadas finitas [x, y]."
        )
    if not math.isfinite(scenario.manipulation_grasp_yaw):
        raise ScenarioValidationError("manipulation_grasp_yaw deve ser finito.")

    for label, value in (
        ("cylinder_radius", scenario.cylinder_radius),
        ("cylinder_height", scenario.cylinder_height),
        ("cube_size", scenario.cube_size),
        ("manipulation_home_height", scenario.manipulation_home_height),
        ("manipulation_release_height", scenario.manipulation_release_height),
    ):
        if not math.isfinite(value) or value <= 0.0:
            raise ScenarioValidationError(f"{label} deve ser finito e positivo.")
    if (
        not math.isfinite(scenario.cylinder_safe_distance)
        or scenario.cylinder_safe_distance < 0.0
    ):
        raise ScenarioValidationError(
            "cylinder_safe_distance deve ser finito e nao negativo."
        )

    # 1. Coerencia de alturas entre cilindro, cubo, deposito e HOME.
    if (
        scenario.cylinder_height < limits.min_table_height - 1e-9
        or scenario.cylinder_height > limits.max_table_height + 1e-9
    ):
        raise ScenarioValidationError(
            f"Altura do cilindro fora da faixa permitida: "
            f"{scenario.cylinder_height:.4f} m nao pertence a "
            f"[{limits.min_table_height:.4f}, {limits.max_table_height:.4f}] m."
        )

    expected_cube_z = scenario.cylinder_height + 0.5 * scenario.cube_size
    if abs(scenario.cube_position[2] - expected_cube_z) > limits.height_tolerance:
        raise ScenarioValidationError(
            f"Altura do cubo incoerente com o cilindro: cube_z="
            f"{scenario.cube_position[2]:.4f} m, esperado "
            f"cylinder_height + cube_size/2 = {expected_cube_z:.4f} m."
        )

    drop_box_top_z = limits.drop_box_center_z + 0.5 * limits.drop_box_size[2]
    min_release_z = drop_box_top_z + 0.5 * scenario.cube_size
    if scenario.manipulation_release_height < min_release_z - 1e-9:
        raise ScenarioValidationError(
            f"Altura de soltura incoerente com a caixa de deposito: "
            f"release_height={scenario.manipulation_release_height:.4f} m < "
            f"topo_caixa + cubo/2 = {min_release_z:.4f} m."
        )

    if scenario.manipulation_home_height < scenario.cube_position[2] - 1e-9:
        raise ScenarioValidationError(
            f"Altura HOME ({scenario.manipulation_home_height:.4f} m) e menor "
            f"que a altura do cubo ({scenario.cube_position[2]:.4f} m)."
        )
    if scenario.manipulation_home_height < scenario.manipulation_release_height - 1e-9:
        raise ScenarioValidationError(
            f"Altura HOME ({scenario.manipulation_home_height:.4f} m) e menor "
            f"que a altura de soltura ({scenario.manipulation_release_height:.4f} m)."
        )

    # 2. Apoio do cubo sobre o cilindro da mesa.
    cube_to_cylinder_xy = math.hypot(
        scenario.cube_position[0] - scenario.cylinder_position[0],
        scenario.cube_position[1] - scenario.cylinder_position[1],
    )
    max_cube_offset = scenario.cylinder_radius - 0.5 * scenario.cube_size
    if max_cube_offset < 0.0:
        raise ScenarioValidationError(
            "cylinder_radius e menor que metade da aresta do cubo."
        )
    if cube_to_cylinder_xy > max_cube_offset + 1e-9:
        raise ScenarioValidationError(
            f"Cubo deslocado demais em relacao ao cilindro: distancia="
            f"{cube_to_cylinder_xy:.4f} m > limite={max_cube_offset:.4f} m."
        )

    # 3. Conversao para o frame DH 'base' e verificacao de workspace + alcance.
    cube_base = _scene_to_base_xyz(
        scenario.cube_position,
        scenario.manipulation_object_frame,
    )
    drop_base = _scene_to_base_xyz(
        (
            scenario.drop_position[0],
            scenario.drop_position[1],
            scenario.manipulation_release_height,
        ),
        scenario.manipulation_object_frame,
    )

    _check_inside_workspace(
        cube_base,
        label="Cubo",
        bounds=limits.workspace_bounds,
        margin=limits.workspace_safe_margin,
    )
    _check_inside_workspace(
        drop_base,
        label="Posicao de deposito",
        bounds=limits.workspace_bounds,
        margin=limits.workspace_safe_margin,
    )

    zmin = limits.workspace_bounds[4] + limits.workspace_safe_margin
    zmax = limits.workspace_bounds[5] - limits.workspace_safe_margin
    if (
        scenario.manipulation_home_height < zmin - 1e-9
        or scenario.manipulation_home_height > zmax + 1e-9
    ):
        raise ScenarioValidationError(
            f"Altura HOME fora do workspace com margem: "
            f"{scenario.manipulation_home_height:.4f} m nao pertence a "
            f"[{zmin:.4f}, {zmax:.4f}] m."
        )

    _check_radial_reach(
        cube_base,
        label="Cubo",
        min_radius=limits.min_radial_distance,
        max_radius=limits.max_radial_distance,
    )
    _check_radial_reach(
        drop_base,
        label="Posicao de deposito",
        min_radius=limits.min_radial_distance,
        max_radius=limits.max_radial_distance,
    )

    # 4. Separacao horizontal entre cilindro da mesa e caixa de deposito.
    drop_box_half_diag = 0.5 * math.hypot(
        limits.drop_box_size[0],
        limits.drop_box_size[1],
    )
    min_table_drop_distance = (
        scenario.cylinder_radius
        + scenario.cylinder_safe_distance
        + drop_box_half_diag
        + limits.min_drop_clearance
    )
    table_drop_distance = math.hypot(
        scenario.drop_position[0] - scenario.cylinder_position[0],
        scenario.drop_position[1] - scenario.cylinder_position[1],
    )
    if table_drop_distance < min_table_drop_distance - 1e-9:
        raise ScenarioValidationError(
            f"Deposito muito proximo do cilindro da mesa: distancia="
            f"{table_drop_distance:.4f} m < minimo={min_table_drop_distance:.4f} m."
        )

    # 5. Validacao opt-in de alcancabilidade geometrica vertical do manipulador.
    if limits.vertical_reach_geometry is not None:
        report = evaluate_scenario_reachability(
            scenario,
            geometry=limits.vertical_reach_geometry,
            home_position_base=limits.home_position_base,
            home_orientation_mode=limits.home_orientation_mode,
        )
        if not report.feasible:
            raise ScenarioReachabilityError(
                f"Cenario {scenario.scenario_id} geometricamente inalcancavel para "
                f"{report.geometry_label}: " + "; ".join(report.reasons)
            )


def evaluate_scenario_reachability(
    scenario: ManipulationScenario,
    *,
    geometry: VerticalReachGeometry,
    home_position_base: Sequence[float] | None = None,
    home_orientation_mode: str = "target",
) -> ScenarioReachabilityReport:
    """Avalia alcancabilidade vertical (cubo/deposito) e do HOME sem rodar o QP."""

    cube_base = _scene_to_base_xyz(
        scenario.cube_position,
        scenario.manipulation_object_frame,
    )
    drop_base = _scene_to_base_xyz(
        (
            scenario.drop_position[0],
            scenario.drop_position[1],
            scenario.manipulation_release_height,
        ),
        scenario.manipulation_object_frame,
    )
    cube_clearance = geometry.vertical_clearance_m(cube_base)
    drop_clearance = geometry.vertical_clearance_m(drop_base)
    margin = float(geometry.min_reach_margin_m)
    reasons: list[str] = []
    if cube_clearance < margin - 1e-9:
        reasons.append(
            f"cubo fora do alcance vertical ({cube_clearance * 1e3:+.2f} mm < "
            f"{margin * 1e3:.2f} mm)"
        )
    if drop_clearance < margin - 1e-9:
        reasons.append(
            f"deposito fora do alcance vertical ({drop_clearance * 1e3:+.2f} mm < "
            f"{margin * 1e3:.2f} mm)"
        )

    home_clearance: float | None = None
    normalized_home_mode = str(home_orientation_mode).strip().lower()
    if home_position_base is not None:
        home_pt = (
            float(home_position_base[0]),
            float(home_position_base[1]),
            min(float(home_position_base[2]), float(scenario.manipulation_home_height)),
        )
        if normalized_home_mode == "target":
            home_clearance = geometry.vertical_clearance_m(home_pt)
            if home_clearance < margin - 1e-9:
                reasons.append(
                    f"HOME fora do alcance vertical ({home_clearance * 1e3:+.2f} mm < "
                    f"{margin * 1e3:.2f} mm)"
                )
        else:
            home_clearance = geometry.spherical_clearance_m(home_pt)
            if home_clearance < margin - 1e-9:
                reasons.append(
                    f"HOME fora do alcance 3D ({home_clearance * 1e3:+.2f} mm < "
                    f"{margin * 1e3:.2f} mm)"
                )

    return ScenarioReachabilityReport(
        geometry_label=geometry.label,
        feasible=len(reasons) == 0,
        min_reach_margin_m=margin,
        cube_vertical_clearance_m=cube_clearance,
        drop_vertical_clearance_m=drop_clearance,
        home_clearance_m=home_clearance,
        home_orientation_mode=normalized_home_mode,
        reasons=tuple(reasons),
    )


@dataclass(frozen=True)
class ExtremeCbfScenario:
    """Cenario extremo documentado onde as restricoes CBF impedem a tarefa com seguranca."""

    scenario: ManipulationScenario
    expected_failure_mode: str
    expected_active_cbf: str
    reachability_expected_feasible: bool
    rationale: str

    def to_dict(self) -> dict[str, object]:
        return {
            "scenario": self.scenario.to_dict(),
            "expected_failure_mode": self.expected_failure_mode,
            "expected_active_cbf": self.expected_active_cbf,
            "reachability_expected_feasible": self.reachability_expected_feasible,
            "rationale": self.rationale,
        }


# Pose HOME inicial tipica do UR3e+RG2 em 'base' com z limitado a 0.30 m.
DEFAULT_UR3E_RG2_HOME_BASE: tuple[float, float, float] = (-0.0005, -0.4411, 0.30)


def build_validated_robust_scenarios(
    *,
    ur_type: str = "ur3e",
    onrobot_type: str = "rg2",
    min_reach_margin_m: float = 0.010,
    home_position_base: tuple[float, float, float] = DEFAULT_UR3E_RG2_HOME_BASE,
    home_orientation_mode: str = "position_only",
) -> tuple[ManipulationScenario, ...]:
    """Constroi e valida 10 cenarios robustos variados (posicoes, alturas, yaws, depositos)."""

    reach_geometry = get_vertical_reach_geometry(
        ur_type=ur_type,
        onrobot_type=onrobot_type,
        min_reach_margin_m=min_reach_margin_m,
    )
    limits = ScenarioValidationLimits(
        vertical_reach_geometry=reach_geometry,
        home_position_base=home_position_base,
        home_orientation_mode=home_orientation_mode,
    )

    specs: tuple[tuple[str, tuple[float, float], float, float, tuple[float, float]], ...] = (
        ("robust_01_front_base", (-0.35, 0.00), 0.15, 0.0, (-0.30, 0.18)),
        ("robust_02_lateral_high200", (-0.28, -0.20), 0.20, 0.0, (-0.10, 0.33)),
        ("robust_03_front_low120", (-0.35, 0.00), 0.12, 0.0, (-0.32, 0.20)),
        ("robust_04_front_yaw90_cross", (-0.35, 0.00), 0.18, math.pi / 2.0, (0.16, -0.27)),
        # Substitui (-0.15, 0.28, h=0.18) que ficava diretamente sob o plano
        # inicial de link_1 em base (+0.15, -0.28), gerando equilibrio local
        # reativo entre link_1_obj_1__cylinder (99.8%) e self_collision (97.0%).
        # Mantem cobertura do Quadrante 2 (-X, +Y) com yaw=+pi/2.
        ("robust_05_quad2_mid_yaw90", (-0.26, 0.24), 0.15, math.pi / 2.0, (-0.34, 0.02)),
        ("robust_06_quad1_mid_yaw0", (0.26, 0.20), 0.18, 0.0, (-0.32, 0.20)),
        ("robust_07_edge_xmin_h150", (-0.39, -0.05), 0.15, 0.0, (-0.35, 0.22)),
        ("robust_08_quad3_low_yawm90", (-0.28, -0.20), 0.12, -math.pi / 2.0, (0.16, -0.27)),
        ("robust_09_quad4_yaw45", (0.24, -0.22), 0.15, math.pi / 4.0, (-0.22, -0.26)),
        ("robust_10_outer_low070_diag", (-0.38, -0.20), 0.07, 0.0, (0.30, 0.20)),
    )
    scenarios: list[ManipulationScenario] = []
    for idx, (sid, cube_xy, height, yaw, drop_xy) in enumerate(specs):
        scenarios.append(
            build_manipulation_scenario(
                index=idx,
                scenario_id=sid,
                category="robust_validated",
                cube_xy=cube_xy,
                cylinder_height=height,
                grasp_yaw=yaw,
                drop_xy=drop_xy,
                limits=limits,
            )
        )
    return tuple(scenarios)


def build_extreme_cbf_scenarios() -> tuple[ExtremeCbfScenario, ...]:
    """Retorna cenarios extremos documentados onde as CBFs impedem a tarefa com seguranca."""

    return (
        ExtremeCbfScenario(
            scenario=ManipulationScenario(
                index=0,
                scenario_id="extreme_01_workspace_boundary_blocked",
                category="extreme_cbf",
                cube_position=(-0.43, 0.0, 0.17),
                drop_position=(-0.30, 0.18),
                cylinder_position=(-0.43, 0.0),
                cylinder_radius=0.08,
                cylinder_height=0.15,
                cylinder_safe_distance=0.01,
                cube_size=0.04,
                manipulation_grasp_yaw=0.0,
            ),
            expected_failure_mode="safe_timeout_on_workspace_barrier",
            expected_active_cbf="workspace",
            reachability_expected_feasible=True,
            rationale=(
                "Cubo posicionado em x_scene=-0.43 m (x_base=+0.43 m), alem da face "
                "efetiva x_max - margin = +0.40 m do envelope cartesiano. A CBF de "
                "workspace deve travar o TCP exatamente na fronteira segura "
                "(h_workspace ~ 0 m, ~30 mm antes do alvo), sem violacao do envelope "
                "e sem QP inviavel."
            ),
        ),
        ExtremeCbfScenario(
            scenario=ManipulationScenario(
                index=1,
                scenario_id="extreme_02_high_table_cylinder_cbf_and_reach",
                category="extreme_cbf",
                cube_position=(-0.18, 0.26, 0.27),
                drop_position=(0.16, -0.27),
                cylinder_position=(-0.18, 0.26),
                cylinder_radius=0.08,
                cylinder_height=0.25,
                cylinder_safe_distance=0.01,
                cube_size=0.04,
                manipulation_grasp_yaw=0.0,
            ),
            expected_failure_mode="safe_timeout_on_cylinder_cbf_and_reach_limit",
            expected_active_cbf="cylinder",
            reachability_expected_feasible=False,
            rationale=(
                "Geometria equivalente ao cenario 03 diagonal (mesa alta 0.25 m, "
                "cubo z=0.27 m). Combina alvo fisicamente fora do alcance vertical "
                "do UR3e+RG2 (-16.94 mm) com bloqueio ativo da CBF do cilindro da mesa, "
                "retendo a garra com seguranca sem colisao nem QP inviavel."
            ),
        ),
        ExtremeCbfScenario(
            scenario=ManipulationScenario(
                index=2,
                scenario_id="extreme_03_inner_high_table_initial_cbf_infeasible",
                category="extreme_cbf",
                cube_position=(-0.19, 0.08, 0.29),
                drop_position=(0.38, -0.14),
                cylinder_position=(-0.19, 0.08),
                cylinder_radius=0.08,
                cylinder_height=0.27,
                cylinder_safe_distance=0.01,
                cube_size=0.04,
                manipulation_grasp_yaw=math.pi / 2.0,
            ),
            expected_failure_mode="safe_immediate_qp_infeasible_zero_command",
            expected_active_cbf="cylinder",
            reachability_expected_feasible=False,
            rationale=(
                "Mesa alta (0.27 m) proxima demais da coluna do robo (r=0.206 m): "
                "ja na configuracao inicial a barreira da mesa e negativa "
                "(h_cylinder ~ -8.4 mm), levando o OSQP a reportar primal infeasible "
                "(codigo 3) em t=0.00 s e impondo parada imediata (qdot=0)."
            ),
        ),
    )


def build_manipulation_scenario(
    *,
    index: int,
    scenario_id: str,
    category: str,
    cube_xy: Sequence[float],
    cylinder_height: float,
    grasp_yaw: float,
    drop_xy: Sequence[float],
    cylinder_xy: Sequence[float] | None = None,
    limits: ScenarioValidationLimits = ScenarioValidationLimits(),
) -> ManipulationScenario:
    """Constroi e valida um unico cenario de manipulacao."""

    if len(cube_xy) != 2:
        raise ScenarioValidationError("cube_xy deve conter dois valores [x, y].")
    if len(drop_xy) != 2:
        raise ScenarioValidationError("drop_xy deve conter dois valores [x, y].")
    table_xy = cube_xy if cylinder_xy is None else cylinder_xy
    if len(table_xy) != 2:
        raise ScenarioValidationError("cylinder_xy deve conter dois valores [x, y].")

    cube_x, cube_y = float(cube_xy[0]), float(cube_xy[1])
    table_x, table_y = float(table_xy[0]), float(table_xy[1])
    drop_x, drop_y = float(drop_xy[0]), float(drop_xy[1])
    height = float(cylinder_height)
    cube_z = round(height + 0.5 * limits.cube_size, 6)

    scenario = ManipulationScenario(
        index=int(index),
        scenario_id=str(scenario_id),
        category=str(category),
        cube_position=(cube_x, cube_y, cube_z),
        drop_position=(drop_x, drop_y),
        cylinder_position=(table_x, table_y),
        cylinder_radius=float(limits.cylinder_radius),
        cylinder_height=height,
        cylinder_safe_distance=float(limits.cylinder_safe_distance),
        cube_size=float(limits.cube_size),
        manipulation_grasp_yaw=float(grasp_yaw),
        manipulation_object_frame=limits.object_frame,
        manipulation_home_mode="initial",
        manipulation_home_height=float(limits.manipulation_home_height),
        manipulation_release_height=float(limits.manipulation_release_height),
    )
    validate_manipulation_scenario(scenario, limits=limits)
    return scenario


def generate_scenario_matrix(
    *,
    cube_xy_positions: Sequence[tuple[float, float]] = DEFAULT_GRID_CUBE_XY,
    cylinder_heights: Sequence[float] = DEFAULT_GRID_CYLINDER_HEIGHTS,
    grasp_yaws: Sequence[float] = DEFAULT_GRID_GRASP_YAWS,
    drop_positions: Sequence[tuple[float, float]] = DEFAULT_GRID_DROP_XY,
    include_workspace_edge_cases: bool = True,
    workspace_edge_cases: Sequence[EdgeCaseSpec] = DEFAULT_WORKSPACE_EDGE_CASES,
    limits: ScenarioValidationLimits = ScenarioValidationLimits(),
    id_prefix: str = "manipulation_matrix",
) -> tuple[ManipulationScenario, ...]:
    """Gera grade deterministica de cenarios validados de robustez.

    Qualquer combinacao invalida levanta ``ScenarioValidationError`` com
    diagnostico explicito.
    """

    _validate_limits(limits)
    if not id_prefix.strip():
        raise ScenarioValidationError("id_prefix nao pode ser vazio.")
    if not cube_xy_positions:
        raise ScenarioValidationError("cube_xy_positions nao pode ser vazio.")
    if not cylinder_heights:
        raise ScenarioValidationError("cylinder_heights nao pode ser vazio.")
    if not grasp_yaws:
        raise ScenarioValidationError("grasp_yaws nao pode ser vazio.")
    if not drop_positions:
        raise ScenarioValidationError("drop_positions nao pode ser vazio.")

    scenarios: list[ManipulationScenario] = []
    seen_ids: set[str] = set()
    next_index = 0

    for cube_xy in cube_xy_positions:
        for height in cylinder_heights:
            for yaw in grasp_yaws:
                for drop_xy in drop_positions:
                    scenario_id = (
                        f"{id_prefix}_{next_index:03d}_"
                        f"cx{_format_coord_tag(cube_xy[0])}_"
                        f"cy{_format_coord_tag(cube_xy[1])}_"
                        f"h{int(round(height * 1000.0)):03d}_"
                        f"{_format_yaw_tag(yaw)}_"
                        f"dx{_format_coord_tag(drop_xy[0])}_"
                        f"dy{_format_coord_tag(drop_xy[1])}"
                    )
                    if scenario_id in seen_ids:
                        raise ScenarioValidationError(
                            f"ID de cenario duplicado na grade: {scenario_id}."
                        )
                    scenario = build_manipulation_scenario(
                        index=next_index,
                        scenario_id=scenario_id,
                        category="grid",
                        cube_xy=cube_xy,
                        cylinder_height=height,
                        grasp_yaw=yaw,
                        drop_xy=drop_xy,
                        limits=limits,
                    )
                    seen_ids.add(scenario_id)
                    scenarios.append(scenario)
                    next_index += 1

    if include_workspace_edge_cases:
        for edge in workspace_edge_cases:
            scenario_id = (
                f"{id_prefix}_{next_index:03d}_{edge.tag}_"
                f"h{int(round(edge.cylinder_height * 1000.0)):03d}_"
                f"{_format_yaw_tag(edge.grasp_yaw)}"
            )
            if scenario_id in seen_ids:
                raise ScenarioValidationError(
                    f"ID de cenario duplicado nos casos de borda: {scenario_id}."
                )
            scenario = build_manipulation_scenario(
                index=next_index,
                scenario_id=scenario_id,
                category="workspace_edge",
                cube_xy=edge.cube_xy,
                cylinder_height=edge.cylinder_height,
                grasp_yaw=edge.grasp_yaw,
                drop_xy=edge.drop_xy,
                limits=limits,
            )
            seen_ids.add(scenario_id)
            scenarios.append(scenario)
            next_index += 1

    return tuple(scenarios)


def select_scenario(
    selector: int | str,
    scenarios: Sequence[ManipulationScenario] | None = None,
) -> ManipulationScenario:
    """Seleciona um cenario da matriz por indice inteiro (0-based) ou ID."""

    matrix = tuple(generate_scenario_matrix() if scenarios is None else scenarios)
    if not matrix:
        raise ScenarioValidationError("Matriz de cenarios esta vazia.")

    if isinstance(selector, int) and not isinstance(selector, bool):
        if selector < 0 or selector >= len(matrix):
            raise ScenarioValidationError(
                f"Indice de cenario fora da faixa: {selector} "
                f"(valido: 0..{len(matrix) - 1})."
            )
        return matrix[selector]

    raw = str(selector).strip()
    if not raw:
        raise ScenarioValidationError("Seletor de cenario nao pode ser vazio.")

    for scenario in matrix:
        if scenario.scenario_id == raw:
            return scenario

    try:
        index = int(raw)
    except ValueError as error:
        sample_ids = ", ".join(item.scenario_id for item in matrix[:3])
        raise ScenarioValidationError(
            f"Cenario desconhecido: {raw!r}. Informe um indice em "
            f"0..{len(matrix) - 1} ou um scenario_id valido (ex.: {sample_ids})."
        ) from error

    if index < 0 or index >= len(matrix):
        raise ScenarioValidationError(
            f"Indice de cenario fora da faixa: {index} "
            f"(valido: 0..{len(matrix) - 1})."
        )
    return matrix[index]


def _format_ros2_launch_args(arguments: Mapping[str, str]) -> str:
    return " ".join(f"{key}:={value!r}" for key, value in arguments.items())


def main(argv: Sequence[str] | None = None) -> int:
    """Utilitario CLI para listar e inspecionar cenarios da matriz."""

    parser = argparse.ArgumentParser(
        description=(
            "Lista ou exporta parametros de cenarios da matriz de robustez."
        )
    )
    parser.add_argument(
        "--list",
        action="store_true",
        help="Lista todos os cenarios disponiveis com indice, categoria e ID.",
    )
    parser.add_argument(
        "--scenario",
        default=None,
        help="Indice (0-based) ou scenario_id a consultar.",
    )
    parser.add_argument(
        "--format",
        choices=("json", "control-args", "sim-args"),
        default="json",
        help="Formato de saida ao consultar um cenario.",
    )
    args = parser.parse_args(argv)

    matrix = generate_scenario_matrix()
    if args.list or args.scenario is None:
        for item in matrix:
            print(
                f"[{item.index:02d}] ({item.category:14s}) {item.scenario_id} | "
                f"cube={list(item.cube_position)} drop={list(item.drop_position)} "
                f"h={item.cylinder_height:.3f} yaw={item.manipulation_grasp_yaw:.3f}"
            )
        return 0

    try:
        scenario = select_scenario(args.scenario, matrix)
    except ScenarioValidationError as error:
        print(f"Erro: {error}", file=sys.stderr)
        return 2

    if args.format == "json":
        print(json.dumps(scenario.to_dict(), indent=2, ensure_ascii=False))
    elif args.format == "control-args":
        print(_format_ros2_launch_args(scenario.to_control_launch_arguments()))
    else:
        print(_format_ros2_launch_args(scenario.to_simulation_launch_arguments()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
