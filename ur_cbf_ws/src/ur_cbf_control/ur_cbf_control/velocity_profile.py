"""Resolucao opt-in de ganhos, tolerancias e holds por perfil e waypoint.

Modulo Python puro (sem dependencia de ROS) que concentra a logica de
desempenho de velocidade, preservando integralmente o comportamento padrao
quando os novos parametros permanecem nos valores default.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from ur_cbf_control.trajectory import SUPPORTED_TRAJECTORY_PROFILES


class VelocityProfileError(ValueError):
    """Indica configuracao invalida de ganhos, tolerancias ou holds."""


SUPPORTED_TASK_TYPES = ("cartesian", "manipulation")
SUPPORTED_HOME_ORIENTATION_MODES = ("target", "initial", "position_only")
SUPPORTED_ORIENTATION_ERROR_MODES = ("vee", "log")
DISABLED_INTERMEDIATE_HOLD_SENTINEL = -1.0


def _normalize_gain_triple(
    values: Sequence[float],
    *,
    label: str,
    allow_all_zero: bool = False,
) -> tuple[tuple[float, float, float], bool]:
    items = tuple(float(value) for value in values)
    if len(items) == 1:
        items = (items[0], items[0], items[0])
    if len(items) != 3:
        raise VelocityProfileError(f"{label} deve conter 1 ou 3 valores.")
    if not all(math.isfinite(value) for value in items):
        raise VelocityProfileError(f"{label} deve conter apenas valores finitos.")
    if allow_all_zero and all(value == 0.0 for value in items):
        return (0.0, 0.0, 0.0), False
    if any(value <= 0.0 for value in items):
        if allow_all_zero:
            raise VelocityProfileError(
                f"{label} deve ser [0.0, 0.0, 0.0] (desativado) ou conter "
                "apenas valores positivos."
            )
        raise VelocityProfileError(f"{label} deve conter apenas valores positivos.")
    return items, True


def _validate_positive(value: float, label: str) -> float:
    normalized = float(value)
    if not math.isfinite(normalized) or normalized <= 0.0:
        raise VelocityProfileError(f"{label} deve ser finito e positivo.")
    return normalized


@dataclass(frozen=True)
class VelocityProfileConfig:
    """Parametros de entrada do perfil de velocidade e transicao."""

    trajectory_profile: str
    task_type: str
    position_gains: Sequence[float] = (1.0, 1.0, 1.0)
    challenging_position_gains: Sequence[float] = (0.0, 0.0, 0.0)
    orientation_gains: Sequence[float] = (0.5, 0.5, 0.5)
    challenging_orientation_gains: Sequence[float] = (0.0, 0.0, 0.0)
    couple_orientation_gains_to_position: bool = False
    max_angular_speed: float = 0.0
    manipulation_home_orientation_mode: str = "target"
    orientation_error_mode: str = "vee"
    grasp_yaw_symmetry_pi: bool = False
    position_tolerance: float = 0.001
    intermediate_waypoint_tolerance: float = 0.0
    success_hold_duration: float = 0.5
    intermediate_hold_duration: float = DISABLED_INTERMEDIATE_HOLD_SENTINEL
    settle_duration: float = 0.5
    max_cartesian_speed: float = 0.01
    max_abs_joint_velocity: float = 0.10
    complex_max_cartesian_speed: float = 0.08
    complex_max_abs_joint_velocity: float = 0.60
    max_control_duration: float = 30.0
    max_wall_control_duration: float = 180.0
    complex_max_control_duration: float = 120.0
    complex_max_wall_control_duration: float = 600.0


@dataclass(frozen=True)
class ResolvedVelocityProfile:
    """Parametros efetivos resolvidos apos aplicacao opt-in do perfil."""

    configured_position_gains: tuple[float, float, float]
    challenging_position_gains: tuple[float, float, float]
    effective_position_gains: tuple[float, float, float]
    challenging_gains_applied: bool
    configured_orientation_gains: tuple[float, float, float]
    challenging_orientation_gains: tuple[float, float, float]
    effective_orientation_gains: tuple[float, float, float]
    challenging_orientation_gains_applied: bool
    orientation_gains_coupled: bool
    configured_max_angular_speed: float
    effective_max_angular_speed: float | None
    manipulation_home_orientation_mode: str
    orientation_error_mode: str
    grasp_yaw_symmetry_pi: bool
    final_position_tolerance: float
    configured_intermediate_tolerance: float
    intermediate_position_tolerance: float
    final_hold_duration: float
    configured_intermediate_hold_duration: float
    intermediate_hold_duration: float
    settle_duration: float
    max_cartesian_speed: float
    max_abs_joint_velocity: float
    max_control_duration: float
    max_wall_control_duration: float

    @staticmethod
    def _validate_waypoint(waypoint_index: int, waypoint_count: int) -> bool:
        if waypoint_count <= 0:
            raise VelocityProfileError("waypoint_count deve ser positivo.")
        if waypoint_index < 0 or waypoint_index >= waypoint_count:
            raise VelocityProfileError(
                f"waypoint_index={waypoint_index} fora da faixa 0..{waypoint_count - 1}."
            )
        return waypoint_index < waypoint_count - 1

    def tolerance_for_waypoint(
        self,
        waypoint_index: int,
        waypoint_count: int,
    ) -> float:
        """Retorna a tolerancia ativa: maior em intermediarios, final mantida."""

        is_intermediate = self._validate_waypoint(waypoint_index, waypoint_count)
        if is_intermediate:
            return self.intermediate_position_tolerance
        return self.final_position_tolerance

    def hold_abort_tolerance_for_waypoint(
        self,
        waypoint_index: int,
        waypoint_count: int,
    ) -> float:
        """Limite de deriva aceitavel durante Phase.HOLDING para o waypoint ativo."""

        return 2.0 * self.tolerance_for_waypoint(waypoint_index, waypoint_count)

    def hold_duration_for_waypoint(
        self,
        waypoint_index: int,
        waypoint_count: int,
    ) -> float:
        """Retorna a duracao do hold ativo: reduzivel em intermediarios."""

        is_intermediate = self._validate_waypoint(waypoint_index, waypoint_count)
        if is_intermediate:
            return self.intermediate_hold_duration
        return self.final_hold_duration

    def is_hold_completed(
        self,
        *,
        elapsed_simulated: float,
        waypoint_index: int,
        waypoint_count: int,
    ) -> bool:
        """Verifica conclusao do hold, suportando ``intermediate_hold_duration=0``."""

        elapsed = float(elapsed_simulated)
        if not math.isfinite(elapsed) or elapsed < -1e-9:
            raise VelocityProfileError(
                "elapsed_simulated deve ser finito e nao negativo."
            )
        required = self.hold_duration_for_waypoint(waypoint_index, waypoint_count)
        if required == 0.0:
            return True
        return max(0.0, elapsed) >= required

    def to_record(self) -> dict[str, object]:
        """Serializa o perfil resolvido para registro no JSON experimental."""

        return {
            "configured_position_gains": list(self.configured_position_gains),
            "challenging_position_gains": list(self.challenging_position_gains),
            "effective_position_gains": list(self.effective_position_gains),
            "challenging_gains_applied": self.challenging_gains_applied,
            "configured_orientation_gains": list(
                self.configured_orientation_gains
            ),
            "challenging_orientation_gains": list(
                self.challenging_orientation_gains
            ),
            "effective_orientation_gains": list(self.effective_orientation_gains),
            "challenging_orientation_gains_applied": (
                self.challenging_orientation_gains_applied
            ),
            "orientation_gains_coupled": self.orientation_gains_coupled,
            "configured_max_angular_speed": self.configured_max_angular_speed,
            "effective_max_angular_speed": self.effective_max_angular_speed,
            "manipulation_home_orientation_mode": (
                self.manipulation_home_orientation_mode
            ),
            "orientation_error_mode": self.orientation_error_mode,
            "grasp_yaw_symmetry_pi": self.grasp_yaw_symmetry_pi,
            "final_position_tolerance": self.final_position_tolerance,
            "configured_intermediate_tolerance": (
                self.configured_intermediate_tolerance
            ),
            "effective_intermediate_tolerance": (
                self.intermediate_position_tolerance
            ),
            "final_hold_duration": self.final_hold_duration,
            "configured_intermediate_hold_duration": (
                self.configured_intermediate_hold_duration
            ),
            "effective_intermediate_hold_duration": (
                self.intermediate_hold_duration
            ),
            "settle_duration": self.settle_duration,
            "max_cartesian_speed": self.max_cartesian_speed,
            "max_abs_joint_velocity": self.max_abs_joint_velocity,
            "max_control_duration": self.max_control_duration,
            "max_wall_control_duration": self.max_wall_control_duration,
        }


def resolve_velocity_profile(
    config: VelocityProfileConfig,
) -> ResolvedVelocityProfile:
    """Valida e resolve ganhos, tolerancias, holds e limites efetivos."""

    profile = str(config.trajectory_profile).strip().lower()
    if profile not in SUPPORTED_TRAJECTORY_PROFILES:
        raise VelocityProfileError(
            "trajectory_profile deve ser simple, complex ou challenging."
        )
    task_type = str(config.task_type).strip().lower()
    if task_type not in SUPPORTED_TASK_TYPES:
        raise VelocityProfileError("task_type deve ser cartesian ou manipulation.")

    base_gains, _ = _normalize_gain_triple(
        config.position_gains,
        label="position_gains",
        allow_all_zero=False,
    )
    challenging_gains, challenging_enabled = _normalize_gain_triple(
        config.challenging_position_gains,
        label="challenging_position_gains",
        allow_all_zero=True,
    )
    applies_challenging_gains = challenging_enabled and (
        profile == "challenging" or task_type == "manipulation"
    )
    effective_gains = (
        challenging_gains if applies_challenging_gains else base_gains
    )

    base_ori_gains, _ = _normalize_gain_triple(
        config.orientation_gains,
        label="orientation_gains",
        allow_all_zero=False,
    )
    challenging_ori_gains, challenging_ori_enabled = _normalize_gain_triple(
        config.challenging_orientation_gains,
        label="challenging_orientation_gains",
        allow_all_zero=True,
    )
    applies_challenging_ori_gains = challenging_ori_enabled and (
        profile == "challenging" or task_type == "manipulation"
    )
    orientation_gains_coupled = False
    if applies_challenging_ori_gains:
        effective_ori_gains = challenging_ori_gains
    elif config.couple_orientation_gains_to_position and applies_challenging_gains:
        scale_ratios = tuple(
            eff / base for eff, base in zip(effective_gains, base_gains)
        )
        mean_scale = sum(scale_ratios) / 3.0
        effective_ori_gains = tuple(
            gain * mean_scale for gain in base_ori_gains
        )
        orientation_gains_coupled = True
    else:
        effective_ori_gains = base_ori_gains

    raw_max_angular_speed = float(config.max_angular_speed)
    if not math.isfinite(raw_max_angular_speed) or raw_max_angular_speed < 0.0:
        raise VelocityProfileError(
            "max_angular_speed deve ser finito e nao negativo "
            "(0.0 preserva saturacao combinada)."
        )
    effective_max_angular_speed = (
        None if raw_max_angular_speed == 0.0 else raw_max_angular_speed
    )

    home_orientation_mode = str(
        config.manipulation_home_orientation_mode
    ).strip().lower()
    if home_orientation_mode not in SUPPORTED_HOME_ORIENTATION_MODES:
        raise VelocityProfileError(
            "manipulation_home_orientation_mode deve ser target, initial ou "
            "position_only."
        )

    orientation_error_mode = str(
        config.orientation_error_mode
    ).strip().lower()
    if orientation_error_mode not in SUPPORTED_ORIENTATION_ERROR_MODES:
        raise VelocityProfileError(
            "orientation_error_mode deve ser vee ou log."
        )

    final_tolerance = _validate_positive(
        config.position_tolerance,
        "position_tolerance",
    )
    raw_intermediate_tolerance = float(config.intermediate_waypoint_tolerance)
    if (
        not math.isfinite(raw_intermediate_tolerance)
        or raw_intermediate_tolerance < 0.0
    ):
        raise VelocityProfileError(
            "intermediate_waypoint_tolerance deve ser finito e nao negativo "
            "(0.0 herda position_tolerance)."
        )
    if raw_intermediate_tolerance == 0.0:
        effective_intermediate_tolerance = final_tolerance
    else:
        if raw_intermediate_tolerance < final_tolerance - 1e-12:
            raise VelocityProfileError(
                "intermediate_waypoint_tolerance nao pode ser menor que "
                "position_tolerance."
            )
        effective_intermediate_tolerance = raw_intermediate_tolerance

    final_hold = _validate_positive(
        config.success_hold_duration,
        "success_hold_duration",
    )
    raw_intermediate_hold = float(config.intermediate_hold_duration)
    if not math.isfinite(raw_intermediate_hold):
        raise VelocityProfileError(
            "intermediate_hold_duration deve ser finito."
        )
    if math.isclose(
        raw_intermediate_hold,
        DISABLED_INTERMEDIATE_HOLD_SENTINEL,
        rel_tol=0.0,
        abs_tol=1e-12,
    ):
        effective_intermediate_hold = final_hold
    elif raw_intermediate_hold < 0.0:
        raise VelocityProfileError(
            "intermediate_hold_duration deve ser -1.0 (herda "
            "success_hold_duration) ou nao negativo (>= 0.0)."
        )
    else:
        effective_intermediate_hold = raw_intermediate_hold

    settle_duration = _validate_positive(
        config.settle_duration,
        "settle_duration",
    )
    max_cartesian_speed = _validate_positive(
        config.max_cartesian_speed,
        "max_cartesian_speed",
    )
    max_abs_joint_velocity = _validate_positive(
        config.max_abs_joint_velocity,
        "max_abs_joint_velocity",
    )
    complex_max_cartesian_speed = _validate_positive(
        config.complex_max_cartesian_speed,
        "complex_max_cartesian_speed",
    )
    complex_max_abs_joint_velocity = _validate_positive(
        config.complex_max_abs_joint_velocity,
        "complex_max_abs_joint_velocity",
    )
    max_control_duration = _validate_positive(
        config.max_control_duration,
        "max_control_duration",
    )
    max_wall_control_duration = _validate_positive(
        config.max_wall_control_duration,
        "max_wall_control_duration",
    )
    complex_max_control_duration = _validate_positive(
        config.complex_max_control_duration,
        "complex_max_control_duration",
    )
    complex_max_wall_control_duration = _validate_positive(
        config.complex_max_wall_control_duration,
        "complex_max_wall_control_duration",
    )

    if profile in {"complex", "challenging"}:
        effective_cart_speed = complex_max_cartesian_speed
        effective_joint_vel = complex_max_abs_joint_velocity
        effective_sim_duration = complex_max_control_duration
        effective_wall_duration = complex_max_wall_control_duration
    else:
        effective_cart_speed = max_cartesian_speed
        effective_joint_vel = max_abs_joint_velocity
        effective_sim_duration = max_control_duration
        effective_wall_duration = max_wall_control_duration

    return ResolvedVelocityProfile(
        configured_position_gains=base_gains,
        challenging_position_gains=challenging_gains,
        effective_position_gains=effective_gains,
        challenging_gains_applied=applies_challenging_gains,
        configured_orientation_gains=base_ori_gains,
        challenging_orientation_gains=challenging_ori_gains,
        effective_orientation_gains=effective_ori_gains,
        challenging_orientation_gains_applied=applies_challenging_ori_gains,
        orientation_gains_coupled=orientation_gains_coupled,
        configured_max_angular_speed=raw_max_angular_speed,
        effective_max_angular_speed=effective_max_angular_speed,
        manipulation_home_orientation_mode=home_orientation_mode,
        orientation_error_mode=orientation_error_mode,
        grasp_yaw_symmetry_pi=bool(config.grasp_yaw_symmetry_pi),
        final_position_tolerance=final_tolerance,
        configured_intermediate_tolerance=raw_intermediate_tolerance,
        intermediate_position_tolerance=effective_intermediate_tolerance,
        final_hold_duration=final_hold,
        configured_intermediate_hold_duration=raw_intermediate_hold,
        intermediate_hold_duration=effective_intermediate_hold,
        settle_duration=settle_duration,
        max_cartesian_speed=effective_cart_speed,
        max_abs_joint_velocity=effective_joint_vel,
        max_control_duration=effective_sim_duration,
        max_wall_control_duration=effective_wall_duration,
    )


def _wrap_angle_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _vertical_rotation_from_yaw(yaw: float) -> tuple[tuple[float, float, float], ...]:
    cx, sx = math.cos(yaw), math.sin(yaw)
    # x = (cx, sx, 0), z = (0, 0, -1), y = z x x = (sx, -cx, 0)
    return (
        (cx, sx, 0.0),
        (sx, -cx, 0.0),
        (0.0, 0.0, -1.0),
    )


def _geodesic_angle_3x3(
    first: Sequence[Sequence[float]],
    second: Sequence[Sequence[float]],
) -> float:
    trace = 0.0
    for i in range(3):
        for j in range(3):
            trace += float(first[j][i]) * float(second[j][i])
    cos_angle = min(1.0, max(-1.0, 0.5 * (trace - 1.0)))
    return math.acos(cos_angle)


def resolve_symmetric_grasp_yaw(
    initial_rotation: Sequence[Sequence[float]],
    requested_yaw: float,
    *,
    symmetry_pi: bool = False,
    hysteresis_rad: float = math.radians(5.0),
) -> tuple[float, bool]:
    """Seleciona entre ``yaw`` e ``yaw + pi`` a orientacao vertical mais curta em SO(3).

    Garras paralelas simetricas de dois dedos (ex.: OnRobot RG2/RG6) produzem
    exatamente o mesmo alinhamento fisico nas faces do cubo sob rotacao de pi
    em torno do eixo Z do TCP. Quando ``symmetry_pi=True`` (opt-in), evita-se
    o caso antipodal (~180 deg) quando ``yaw + pi`` reduz a distancia geodesica
    a partir da pose inicial em mais que ``hysteresis_rad``.
    """

    yaw = float(requested_yaw)
    if not math.isfinite(yaw):
        raise VelocityProfileError("requested_yaw deve ser finito.")
    if not symmetry_pi:
        return yaw, False
    if len(initial_rotation) != 3 or any(len(row) != 3 for row in initial_rotation):
        raise VelocityProfileError("initial_rotation deve ser uma matriz 3x3.")
    if not math.isfinite(hysteresis_rad) or hysteresis_rad < 0.0:
        raise VelocityProfileError("hysteresis_rad deve ser finito e nao negativo.")

    alt_yaw = _wrap_angle_pi(yaw + math.pi)
    angle_req = _geodesic_angle_3x3(initial_rotation, _vertical_rotation_from_yaw(yaw))
    angle_alt = _geodesic_angle_3x3(
        initial_rotation, _vertical_rotation_from_yaw(alt_yaw)
    )
    if angle_alt + hysteresis_rad < angle_req:
        return alt_yaw, True
    return yaw, False
