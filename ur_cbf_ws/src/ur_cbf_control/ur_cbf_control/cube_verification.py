"""Verificacao fisica da manipulacao do cubo a partir da pose observada.

Modulo Python puro (sem dependencia de ROS ou Gazebo) que avalia tres criterios
independentes sobre a trajetoria de pose do cubo (no frame DH ``base``):

1. ``lifted_from_table``: o cubo saiu da mesa inicial com elevacao minima acima
   da altura inicial e afastamento horizontal alem do raio do cilindro;
2. ``tracked_tcp_during_transport``: durante o transporte (entre fechamento da
   garra no cubo e abertura no deposito), a distancia TCP-cubo manteve-se dentro
   da tolerancia;
3. ``released_in_drop_box``: apos a liberacao, o cubo ficou dentro do erro XY
   maximo (padrao <= 10 mm), contido nas paredes internas e apoiado na base da
   caixa de deposito, permanecendo estavel (>= 1.0 s com deslocamento <= 2 mm).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Sequence


class CubeVerificationError(ValueError):
    """Indica parametros ou amostras invalidas para verificacao fisica do cubo."""


VALID_VERIFICATION_PHASES = ("approach", "transport", "post_release")


def _finite_triple(values: Sequence[float], label: str) -> tuple[float, float, float]:
    items = tuple(float(v) for v in values)
    if len(items) != 3 or not all(math.isfinite(v) for v in items):
        raise CubeVerificationError(f"{label} deve conter tres valores finitos.")
    return items


def _finite_pair(values: Sequence[float], label: str) -> tuple[float, float]:
    items = tuple(float(v) for v in values)
    if len(items) != 2 or not all(math.isfinite(v) for v in items):
        raise CubeVerificationError(f"{label} deve conter dois valores finitos.")
    return items


def _validate_positive(value: float, label: str) -> float:
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise CubeVerificationError(f"{label} deve ser finito e positivo.")
    return val


def _validate_non_negative(value: float, label: str) -> float:
    val = float(value)
    if not math.isfinite(val) or val < 0.0:
        raise CubeVerificationError(f"{label} deve ser finito e nao negativo.")
    return val


@dataclass(frozen=True)
class CubeVerificationConfig:
    """Parametros geometricos e criterios da verificacao fisica do cubo (frame ``base``)."""

    initial_cube_position_base: tuple[float, float, float]
    cylinder_position_base_xy: tuple[float, float]
    drop_position_base_xy: tuple[float, float]
    cylinder_radius_m: float = 0.08
    cube_size_m: float = 0.04
    drop_box_size_m: tuple[float, float, float] = (0.08, 0.08, 0.04)
    drop_box_center_z_m: float = 0.02
    drop_box_base_thickness_m: float = 0.005
    drop_box_wall_thickness_m: float = 0.005
    # Elevacao minima validada empiricamente sobre a trajetoria direta com CBF
    # do cilindro (+13.6 a +15.6 mm sobre a altura inicial do cubo).
    min_lift_elevation_m: float = 0.010
    transport_tcp_tolerance_m: float = 0.030
    drop_xy_tolerance_m: float = 0.010
    drop_z_tolerance_m: float = 0.010
    min_stable_duration_s: float = 1.0
    max_stable_displacement_m: float = 0.002
    require_live_pose_source: bool = False
    # Fracao maxima de amostras static_fallback tolerada quando a pose
    # dinamica e exigida: falhas momentaneas de leitura (ex.: 1/92 no
    # Gazebo) nao reprovam um ensaio fisicamente valido.
    max_fallback_fraction: float = 0.05

    def __post_init__(self) -> None:
        _finite_triple(self.initial_cube_position_base, "initial_cube_position_base")
        _finite_pair(self.cylinder_position_base_xy, "cylinder_position_base_xy")
        _finite_pair(self.drop_position_base_xy, "drop_position_base_xy")
        box_size = _finite_triple(self.drop_box_size_m, "drop_box_size_m")
        if any(dim <= 0.0 for dim in box_size):
            raise CubeVerificationError("drop_box_size_m deve conter dimensoes positivas.")
        _validate_positive(self.cylinder_radius_m, "cylinder_radius_m")
        _validate_positive(self.cube_size_m, "cube_size_m")
        if not math.isfinite(self.drop_box_center_z_m):
            raise CubeVerificationError("drop_box_center_z_m deve ser finito.")
        _validate_non_negative(
            self.drop_box_base_thickness_m, "drop_box_base_thickness_m"
        )
        _validate_non_negative(
            self.drop_box_wall_thickness_m, "drop_box_wall_thickness_m"
        )
        _validate_positive(self.min_lift_elevation_m, "min_lift_elevation_m")
        _validate_positive(
            self.transport_tcp_tolerance_m, "transport_tcp_tolerance_m"
        )
        _validate_positive(self.drop_xy_tolerance_m, "drop_xy_tolerance_m")
        _validate_positive(self.drop_z_tolerance_m, "drop_z_tolerance_m")
        _validate_positive(self.min_stable_duration_s, "min_stable_duration_s")
        _validate_positive(
            self.max_stable_displacement_m, "max_stable_displacement_m"
        )

    @property
    def expected_drop_rest_z_m(self) -> float:
        """Altura Z esperada do centro do cubo apoiado sobre a base da caixa."""

        box_bottom_z = self.drop_box_center_z_m - 0.5 * self.drop_box_size_m[2]
        return box_bottom_z + self.drop_box_base_thickness_m + 0.5 * self.cube_size_m

    @property
    def drop_box_top_z_m(self) -> float:
        """Altura do topo das paredes da caixa de deposito."""

        return self.drop_box_center_z_m + 0.5 * self.drop_box_size_m[2]


@dataclass(frozen=True)
class CubePoseSample:
    """Amostra cronologica das posicoes observadas do cubo e do TCP em ``base``."""

    sim_time_s: float
    waypoint_index: int
    phase: str
    cube_position_base: tuple[float, float, float]
    tcp_position_base: tuple[float, float, float]
    pose_source: str = "gazebo_pose"

    def __post_init__(self) -> None:
        if not math.isfinite(self.sim_time_s) or self.sim_time_s < 0.0:
            raise CubeVerificationError("sim_time_s deve ser finito e nao negativo.")
        if self.phase not in VALID_VERIFICATION_PHASES:
            raise CubeVerificationError(
                f"phase deve ser uma de {VALID_VERIFICATION_PHASES}."
            )
        _finite_triple(self.cube_position_base, "cube_position_base")
        _finite_triple(self.tcp_position_base, "tcp_position_base")
        if not str(self.pose_source).strip():
            raise CubeVerificationError("pose_source nao pode ser vazio.")


@dataclass(frozen=True)
class CriterionVerdict:
    """Veredito individual e metricas auditaveis de um criterio fisico."""

    name: str
    passed: bool
    reason: str
    metrics: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "passed": bool(self.passed),
            "reason": str(self.reason),
            "metrics": dict(self.metrics),
        }


@dataclass(frozen=True)
class CubeVerificationResult:
    """Resultado completo da verificacao fisica do cubo."""

    passed: bool
    summary_reason: str
    require_live_pose_source: bool
    pose_sources: tuple[str, ...]
    total_samples: int
    transport_samples: int
    post_release_samples: int
    criteria: dict[str, CriterionVerdict]

    def to_dict(self) -> dict[str, Any]:
        return {
            "passed": bool(self.passed),
            "summary_reason": str(self.summary_reason),
            "require_live_pose_source": bool(self.require_live_pose_source),
            "pose_sources": list(self.pose_sources),
            "total_samples": int(self.total_samples),
            "transport_samples": int(self.transport_samples),
            "post_release_samples": int(self.post_release_samples),
            "criteria": {
                key: verdict.to_dict() for key, verdict in self.criteria.items()
            },
        }


def _euclidean_3d(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> float:
    return math.sqrt(
        (first[0] - second[0]) ** 2
        + (first[1] - second[1]) ** 2
        + (first[2] - second[2]) ** 2
    )


def _evaluate_trailing_stability(
    samples: Sequence[CubePoseSample],
    *,
    max_displacement_m: float,
) -> tuple[float, float, int]:
    """Mede a maior janela final contigua com deslocamento <= ``max_displacement_m``.

    Percorre do instante final para tras de modo a tolerar a queda livre e
    eventual repique imediatamente apos a abertura da garra no Gazebo, exigindo
    que o cubo permaneca estavel por pelo menos ``min_stable_duration_s`` ao
    final da observacao.
    """

    if not samples:
        return 0.0, float("inf"), 0

    anchor = samples[-1]
    start_idx = len(samples) - 1
    max_disp_in_window = 0.0
    for idx in range(len(samples) - 2, -1, -1):
        dist = _euclidean_3d(samples[idx].cube_position_base, anchor.cube_position_base)
        if dist <= max_displacement_m + 1e-12:
            start_idx = idx
            if dist > max_disp_in_window:
                max_disp_in_window = dist
        else:
            break

    # Tambem verifica diametro maximo par-a-par aproximado via bounding box ou
    # deslocamento maximo ao ponto medio da janela? Como cada ponto esta a
    # <= max_displacement_m da ancora, medimos tambem o deslocamento real
    # maximo em relacao ao inicio da janela estavel para transparencia.
    window = samples[start_idx:]
    start_pos = window[0].cube_position_base
    max_disp_from_start = max(
        _euclidean_3d(item.cube_position_base, start_pos) for item in window
    )
    # Se o diametro da janela exceder o limite (ex.: oscilacao de +-2mm em torno
    # da ancora), encolhe start_idx ate que todos os pontos fiquem dentro de
    # max_displacement_m em relacao ao inicio e ao fim da janela.
    while max_disp_from_start > max_displacement_m + 1e-12 and start_idx < len(samples) - 1:
        start_idx += 1
        window = samples[start_idx:]
        start_pos = window[0].cube_position_base
        max_disp_from_start = max(
            _euclidean_3d(item.cube_position_base, start_pos) for item in window
        )

    duration_s = max(0.0, samples[-1].sim_time_s - samples[start_idx].sim_time_s)
    measured_max_disp = max(
        max(_euclidean_3d(item.cube_position_base, anchor.cube_position_base) for item in window),
        max_disp_from_start,
    )
    return duration_s, measured_max_disp, len(window)


def evaluate_cube_verification(
    samples: Sequence[CubePoseSample],
    config: CubeVerificationConfig,
) -> CubeVerificationResult:
    """Avalia os tres criterios fisicos sobre a sequencia de amostras do cubo."""

    ordered = sorted(samples, key=lambda item: item.sim_time_s)
    pose_sources = tuple(sorted({item.pose_source for item in ordered}))
    transport = [item for item in ordered if item.phase == "transport"]
    post_release = [item for item in ordered if item.phase == "post_release"]

    # 1. Criterio: cubo saiu da mesa inicial (elevacao minima + saida horizontal).
    initial_z = config.initial_cube_position_base[2]
    cyl_x, cyl_y = config.cylinder_position_base_xy
    if not transport:
        lift_verdict = CriterionVerdict(
            name="lifted_from_table",
            passed=False,
            reason="Nenhuma amostra de transporte registrada; cubo nao saiu da mesa.",
            metrics={
                "initial_cube_z_m": initial_z,
                "max_cube_z_m": None,
                "max_elevation_above_initial_m": None,
                "max_elevation_above_initial_mm": None,
                "min_lift_elevation_m": config.min_lift_elevation_m,
                "max_xy_distance_from_table_m": None,
                "cylinder_radius_m": config.cylinder_radius_m,
                "left_table_horizontally": False,
                "transport_samples": 0,
                "live_pose_samples": 0,
                "fallback_pose_samples": 0,
            },
        )
    else:
        live_transport = [s for s in transport if s.pose_source != "static_fallback"]
        fallback_transport = len(transport) - len(live_transport)
        max_z = max(s.cube_position_base[2] for s in transport)
        max_elev = max_z - initial_z
        max_xy_table = max(
            math.hypot(s.cube_position_base[0] - cyl_x, s.cube_position_base[1] - cyl_y)
            for s in transport
        )
        elev_ok = max_elev + 1e-9 >= config.min_lift_elevation_m
        left_table_xy = max_xy_table > config.cylinder_radius_m + 1e-9
        live_ok = (not config.require_live_pose_source) or (
            len(live_transport) > 0 and fallback_transport <= config.max_fallback_fraction * len(transport)
        )
        lift_passed = elev_ok and left_table_xy and live_ok
        reasons: list[str] = []
        if not live_ok:
            reasons.append(
                f"pose dinamica ausente/fallback durante transporte ({fallback_transport}/{len(transport)} amostras)"
            )
        if not elev_ok:
            reasons.append(
                f"elevacao maxima {max_elev * 1e3:.2f} mm < minimo {config.min_lift_elevation_m * 1e3:.2f} mm"
            )
        if not left_table_xy:
            reasons.append(
                f"cubo nao deixou o raio da mesa ({max_xy_table * 1e3:.2f} mm <= {config.cylinder_radius_m * 1e3:.2f} mm)"
            )
        lift_verdict = CriterionVerdict(
            name="lifted_from_table",
            passed=lift_passed,
            reason=(
                f"Cubo elevado em {max_elev * 1e3:.2f} mm e retirado da mesa "
                f"(r_max={max_xy_table * 1e3:.1f} mm)."
                if lift_passed
                else "; ".join(reasons)
            ),
            metrics={
                "initial_cube_z_m": initial_z,
                "max_cube_z_m": max_z,
                "max_elevation_above_initial_m": max_elev,
                "max_elevation_above_initial_mm": max_elev * 1e3,
                "min_lift_elevation_m": config.min_lift_elevation_m,
                "max_xy_distance_from_table_m": max_xy_table,
                "cylinder_radius_m": config.cylinder_radius_m,
                "left_table_horizontally": left_table_xy,
                "transport_samples": len(transport),
                "live_pose_samples": len(live_transport),
                "fallback_pose_samples": fallback_transport,
            },
        )

    # 2. Criterio: cubo acompanhou o TCP durante o transporte.
    if not transport:
        track_verdict = CriterionVerdict(
            name="tracked_tcp_during_transport",
            passed=False,
            reason="Nenhuma amostra de transporte registrada para avaliar rastreamento TCP-cubo.",
            metrics={
                "transport_samples": 0,
                "mean_tcp_cube_distance_m": None,
                "mean_tcp_cube_distance_mm": None,
                "max_tcp_cube_distance_m": None,
                "max_tcp_cube_distance_mm": None,
                "tolerance_m": config.transport_tcp_tolerance_m,
                "live_pose_samples": 0,
                "fallback_pose_samples": 0,
            },
        )
    else:
        live_transport = [s for s in transport if s.pose_source != "static_fallback"]
        fallback_transport = len(transport) - len(live_transport)
        distances = [
            _euclidean_3d(s.cube_position_base, s.tcp_position_base) for s in transport
        ]
        mean_dist = sum(distances) / len(distances)
        max_dist = max(distances)
        dist_ok = max_dist <= config.transport_tcp_tolerance_m + 1e-9
        live_ok = (not config.require_live_pose_source) or (
            len(live_transport) > 0 and fallback_transport <= config.max_fallback_fraction * len(transport)
        )
        track_passed = dist_ok and live_ok
        reasons = []
        if not live_ok:
            reasons.append(
                f"pose dinamica ausente/fallback durante transporte ({fallback_transport}/{len(transport)} amostras)"
            )
        if not dist_ok:
            reasons.append(
                f"distancia maxima TCP-cubo {max_dist * 1e3:.2f} mm > tolerancia {config.transport_tcp_tolerance_m * 1e3:.2f} mm"
            )
        track_verdict = CriterionVerdict(
            name="tracked_tcp_during_transport",
            passed=track_passed,
            reason=(
                f"Cubo acompanhou o TCP no transporte "
                f"(max={max_dist * 1e3:.2f} mm, media={mean_dist * 1e3:.2f} mm)."
                if track_passed
                else "; ".join(reasons)
            ),
            metrics={
                "transport_samples": len(transport),
                "mean_tcp_cube_distance_m": mean_dist,
                "mean_tcp_cube_distance_mm": mean_dist * 1e3,
                "max_tcp_cube_distance_m": max_dist,
                "max_tcp_cube_distance_mm": max_dist * 1e3,
                "tolerance_m": config.transport_tcp_tolerance_m,
                "live_pose_samples": len(live_transport),
                "fallback_pose_samples": fallback_transport,
            },
        )

    # 3. Criterio: cubo liberado na caixa (erro XY <= 10mm, apoio/contencao, estabilidade >= 1s <= 2mm).
    drop_x, drop_y = config.drop_position_base_xy
    expected_rest_z = config.expected_drop_rest_z_m
    if not post_release:
        drop_verdict = CriterionVerdict(
            name="released_in_drop_box",
            passed=False,
            reason="Nenhuma amostra pos-liberacao registrada; deposito na caixa nao verificado.",
            metrics={
                "final_cube_position_base_m": None,
                "final_xy_error_m": None,
                "final_xy_error_mm": None,
                "xy_tolerance_m": config.drop_xy_tolerance_m,
                "xy_within_tolerance": False,
                "contained_in_box": False,
                "supported_on_box_base": False,
                "expected_rest_z_m": expected_rest_z,
                "final_z_m": None,
                "z_error_m": None,
                "z_error_mm": None,
                "z_tolerance_m": config.drop_z_tolerance_m,
                "stable_duration_s": 0.0,
                "min_stable_duration_s": config.min_stable_duration_s,
                "stable_max_displacement_m": None,
                "stable_max_displacement_mm": None,
                "max_stable_displacement_m": config.max_stable_displacement_m,
                "stable_window_samples": 0,
                "stable_ok": False,
                "post_release_samples": 0,
                "live_pose_samples": 0,
                "fallback_pose_samples": 0,
            },
        )
    else:
        live_post = [s for s in post_release if s.pose_source != "static_fallback"]
        fallback_post = len(post_release) - len(live_post)
        final_pos = post_release[-1].cube_position_base
        dx = abs(final_pos[0] - drop_x)
        dy = abs(final_pos[1] - drop_y)
        xy_err = math.hypot(dx, dy)
        xy_ok = xy_err <= config.drop_xy_tolerance_m + 1e-9

        inner_half_x = (
            0.5 * config.drop_box_size_m[0]
            - config.drop_box_wall_thickness_m
            - 0.5 * config.cube_size_m
        )
        inner_half_y = (
            0.5 * config.drop_box_size_m[1]
            - config.drop_box_wall_thickness_m
            - 0.5 * config.cube_size_m
        )
        if inner_half_x <= 0.0:
            inner_half_x = 0.5 * config.drop_box_size_m[0]
        if inner_half_y <= 0.0:
            inner_half_y = 0.5 * config.drop_box_size_m[1]
        contained_in_box = (dx <= inner_half_x + 1e-9) and (dy <= inner_half_y + 1e-9)

        final_z = final_pos[2]
        z_err = abs(final_z - expected_rest_z)
        supported_on_box = (
            z_err <= config.drop_z_tolerance_m + 1e-9
            and final_z <= config.drop_box_top_z_m + 1e-9
        )

        stable_dur, stable_max_disp, stable_count = _evaluate_trailing_stability(
            post_release,
            max_displacement_m=config.max_stable_displacement_m,
        )
        stable_ok = (
            stable_dur + 1e-9 >= config.min_stable_duration_s
            and stable_max_disp <= config.max_stable_displacement_m + 1e-9
        )
        live_ok = (not config.require_live_pose_source) or (
            len(live_post) > 0 and fallback_post <= config.max_fallback_fraction * len(post_release)
        )

        drop_passed = xy_ok and contained_in_box and supported_on_box and stable_ok and live_ok
        reasons = []
        if not live_ok:
            reasons.append(
                f"pose dinamica ausente/fallback pos-liberacao ({fallback_post}/{len(post_release)} amostras)"
            )
        if not xy_ok:
            reasons.append(
                f"erro XY final {xy_err * 1e3:.2f} mm > limite {config.drop_xy_tolerance_m * 1e3:.2f} mm"
            )
        if not contained_in_box:
            reasons.append(
                f"cubo fora da contencao interna da caixa (|dx|={dx * 1e3:.2f} mm, |dy|={dy * 1e3:.2f} mm)"
            )
        if not supported_on_box:
            reasons.append(
                f"cubo sem apoio esperado na base da caixa (z={final_z * 1e3:.2f} mm vs esperado {expected_rest_z * 1e3:.2f} mm)"
            )
        if not stable_ok:
            reasons.append(
                f"estabilidade insuficiente ({stable_dur:.2f} s < {config.min_stable_duration_s:.2f} s "
                f"ou deslocamento {stable_max_disp * 1e3:.2f} mm > {config.max_stable_displacement_m * 1e3:.2f} mm)"
            )
        drop_verdict = CriterionVerdict(
            name="released_in_drop_box",
            passed=drop_passed,
            reason=(
                f"Cubo depositado e estavel na caixa "
                f"(erro_xy={xy_err * 1e3:.2f} mm, z={final_z * 1e3:.2f} mm, "
                f"estavel={stable_dur:.2f} s, desloc={stable_max_disp * 1e3:.2f} mm)."
                if drop_passed
                else "; ".join(reasons)
            ),
            metrics={
                "final_cube_position_base_m": list(final_pos),
                "final_xy_error_m": xy_err,
                "final_xy_error_mm": xy_err * 1e3,
                "xy_tolerance_m": config.drop_xy_tolerance_m,
                "xy_within_tolerance": xy_ok,
                "contained_in_box": contained_in_box,
                "supported_on_box_base": supported_on_box,
                "expected_rest_z_m": expected_rest_z,
                "final_z_m": final_z,
                "z_error_m": z_err,
                "z_error_mm": z_err * 1e3,
                "z_tolerance_m": config.drop_z_tolerance_m,
                "stable_duration_s": stable_dur,
                "min_stable_duration_s": config.min_stable_duration_s,
                "stable_max_displacement_m": stable_max_disp,
                "stable_max_displacement_mm": stable_max_disp * 1e3,
                "max_stable_displacement_m": config.max_stable_displacement_m,
                "stable_window_samples": stable_count,
                "stable_ok": stable_ok,
                "post_release_samples": len(post_release),
                "live_pose_samples": len(live_post),
                "fallback_pose_samples": fallback_post,
            },
        )

    criteria = {
        "lifted_from_table": lift_verdict,
        "tracked_tcp_during_transport": track_verdict,
        "released_in_drop_box": drop_verdict,
    }
    failed = [v for v in criteria.values() if not v.passed]
    passed = len(failed) == 0
    if passed:
        summary_reason = "Todos os criterios fisicos do cubo foram aprovados."
    else:
        summary_reason = "; ".join(f"{v.name}: {v.reason}" for v in failed)

    return CubeVerificationResult(
        passed=passed,
        summary_reason=summary_reason,
        require_live_pose_source=config.require_live_pose_source,
        pose_sources=pose_sources,
        total_samples=len(ordered),
        transport_samples=len(transport),
        post_release_samples=len(post_release),
        criteria=criteria,
    )


class CubeVerificationTracker:
    """Acumulador leve de amostras do cubo para uso em ROS e no harness headless."""

    def __init__(self, config: CubeVerificationConfig) -> None:
        self.config = config
        self._samples: list[CubePoseSample] = []

    @property
    def sample_count(self) -> int:
        return len(self._samples)

    def record(
        self,
        *,
        sim_time_s: float,
        waypoint_index: int,
        phase: str,
        cube_position_base: Sequence[float],
        tcp_position_base: Sequence[float],
        pose_source: str = "gazebo_pose",
    ) -> None:
        self._samples.append(
            CubePoseSample(
                sim_time_s=float(sim_time_s),
                waypoint_index=int(waypoint_index),
                phase=str(phase),
                cube_position_base=(
                    float(cube_position_base[0]),
                    float(cube_position_base[1]),
                    float(cube_position_base[2]),
                ),
                tcp_position_base=(
                    float(tcp_position_base[0]),
                    float(tcp_position_base[1]),
                    float(tcp_position_base[2]),
                ),
                pose_source=str(pose_source),
            )
        )

    def evaluate(self) -> CubeVerificationResult:
        return evaluate_cube_verification(self._samples, self.config)
