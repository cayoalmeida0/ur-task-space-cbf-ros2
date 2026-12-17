"""Backend padrao de distancias diferenciaveis UAIbot para todas as CBFs.

Centraliza a criacao de obstaculos UAIbot (``Cylinder`` e ``Box``), o cache
compartilhado de frames DH/Jacobianos e primitivas reutilizaveis por ciclo,
warm-start dos pontos testemunha e mitigacao da singularidade axial de
``Cylinder.projection``.

Suporta tanto distancia diferenciavel suavizada GAP (``h > 0, eps > 0`` em
modo C++) quanto distancia Euclidiana exata entre primitivas (``h = 0,
eps = 0`` em modo C++ ou Python), retornando ``CylinderObstacleDistances``,
``BoxObstacleDistances`` e ``SelfCollisionDistances`` para os formuladores
CBF, OSQP e visualizacao de witness points no RViz.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
import time
from typing import Any, Sequence

import numpy as np

from ur_cbf_control.box_obstacle_cbf import BoxObstacleDistances
from ur_cbf_control.cylinder_obstacle_cbf import CylinderObstacleDistances
from ur_cbf_control.self_collision_cbf import SelfCollisionDistances, _skew

DISTANCE_BACKENDS: tuple[str, ...] = ("uaibot",)
UAIBOT_DISTANCE_MODES: tuple[str, ...] = ("auto", "c++", "python")

DEFAULT_DISTANCE_BACKEND = "uaibot"
DEFAULT_UAIBOT_DISTANCE_MODE = "auto"
DEFAULT_UAIBOT_DISTANCE_H = 0.001
DEFAULT_UAIBOT_DISTANCE_EPS = 0.0005
DEFAULT_UAIBOT_DISTANCE_TOLERANCE = 0.0005
DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS = 20

UAIBOT_DISTANCE_GEOMETRY_SOURCE = (
    "ur-task-space-cbf-ros2:ur_cbf_control/uaibot_distance_backend.py"
)

_OFF_AXIS_SEED_PRIMARY = np.array((1.3e-3, -1.7e-3, 1.1e-3), dtype=float)
_OFF_AXIS_SEED_FALLBACK = np.array((0.023, -0.019, 0.017), dtype=float)


class UaibotDistanceBackendError(RuntimeError):
    """Indica parametro, geometria ou resultado invalido do backend UAIbot."""


def resolve_distance_backend(
    global_backend: str,
    override: str = "",
) -> str:
    """Resolve o backend efetivo (exclusivamente ``uaibot``) para uma CBF."""

    normalized_global = str(global_backend).strip().lower()
    if normalized_global == "analytic":
        raise UaibotDistanceBackendError(
            "O backend 'analytic' (esfera envolvente) foi removido; utilize "
            "apenas 'uaibot' (configure uaibot_distance_h=0.0 e "
            "uaibot_distance_eps=0.0 para distancia Euclidiana exata ou "
            "h>0, eps>0 para suavizacao GAP)."
        )
    if normalized_global not in DISTANCE_BACKENDS:
        raise UaibotDistanceBackendError(
            "distance_backend deve ser 'uaibot'; "
            f"recebido: {global_backend!r}."
        )
    normalized_override = str(override).strip().lower()
    if not normalized_override:
        return normalized_global
    if normalized_override == "analytic":
        raise UaibotDistanceBackendError(
            "O backend 'analytic' (esfera envolvente) foi removido; "
            "sobrescrita de backend deve ser '' ou 'uaibot'."
        )
    if normalized_override not in DISTANCE_BACKENDS:
        raise UaibotDistanceBackendError(
            "Sobrescrita de backend de distancia deve ser '' ou 'uaibot'; "
            f"recebido: {override!r}."
        )
    return normalized_override


def resolve_uaibot_distance_mode(
    mode: str,
    *,
    cpp_available: bool | None = None,
) -> str:
    """Resolve ``auto|c++|python`` para o modo efetivo de ``Utils.compute_dist``."""

    normalized = str(mode).strip().lower()
    if normalized not in UAIBOT_DISTANCE_MODES:
        raise UaibotDistanceBackendError(
            "uaibot_distance_mode deve ser 'auto', 'c++' ou 'python'; "
            f"recebido: {mode!r}."
        )
    has_cpp = (
        os.environ.get("CPP_SO_FOUND", "0") == "1"
        if cpp_available is None
        else bool(cpp_available)
    )
    if normalized == "auto":
        return "c++" if has_cpp else "python"
    if normalized == "c++" and not has_cpp:
        raise UaibotDistanceBackendError(
            "uaibot_distance_mode='c++' solicitado, mas a biblioteca nativa "
            "do UAIbot (CPP_SO_FOUND=1) nao esta disponivel neste ambiente."
        )
    return normalized


@dataclass(frozen=True)
class UaibotDistanceConfig:
    """Parametros do avaliador de distancia diferenciavel UAIbot."""

    mode: str = DEFAULT_UAIBOT_DISTANCE_MODE
    h: float = DEFAULT_UAIBOT_DISTANCE_H
    eps: float = DEFAULT_UAIBOT_DISTANCE_EPS
    tolerance: float = DEFAULT_UAIBOT_DISTANCE_TOLERANCE
    max_iterations: int = DEFAULT_UAIBOT_DISTANCE_MAX_ITERATIONS

    def __post_init__(self) -> None:
        normalized_mode = str(self.mode).strip().lower()
        if normalized_mode not in UAIBOT_DISTANCE_MODES:
            raise UaibotDistanceBackendError(
                "uaibot_distance_mode deve ser 'auto', 'c++' ou 'python'; "
                f"recebido: {self.mode!r}."
            )
        object.__setattr__(self, "mode", normalized_mode)
        if not math.isfinite(self.h) or float(self.h) < 0.0:
            raise UaibotDistanceBackendError(
                "uaibot_distance_h deve ser finito e nao negativo."
            )
        if not math.isfinite(self.eps) or float(self.eps) < 0.0:
            raise UaibotDistanceBackendError(
                "uaibot_distance_eps deve ser finito e nao negativo."
            )
        if not math.isfinite(self.tolerance) or float(self.tolerance) <= 0.0:
            raise UaibotDistanceBackendError(
                "uaibot_distance_tolerance deve ser finito e positivo."
            )
        if int(self.max_iterations) <= 0:
            raise UaibotDistanceBackendError(
                "uaibot_distance_max_iterations deve ser inteiro positivo."
            )
        object.__setattr__(self, "h", float(self.h))
        object.__setattr__(self, "eps", float(self.eps))
        object.__setattr__(self, "tolerance", float(self.tolerance))
        object.__setattr__(self, "max_iterations", int(self.max_iterations))

    def effective_params(
        self,
        *,
        cpp_available: bool | None = None,
    ) -> tuple[str, float, float, float, int]:
        """Retorna ``(mode, h, eps, tol, max_iter)`` compativeis com UAIbot 1.2.7."""

        resolved_mode = resolve_uaibot_distance_mode(
            self.mode,
            cpp_available=cpp_available,
        )
        if resolved_mode == "python":
            return resolved_mode, 0.0, 0.0, self.tolerance, self.max_iterations
        return (
            resolved_mode,
            self.h,
            self.eps,
            self.tolerance,
            self.max_iterations,
        )


def _rotation_matrix_from_quaternion(quaternion: Sequence[float]) -> np.ndarray:
    values = np.asarray(quaternion, dtype=float).reshape(-1)
    if values.size != 4 or not np.all(np.isfinite(values)):
        raise UaibotDistanceBackendError(
            "Orientacao quaternaria do obstaculo deve conter quatro valores finitos [x, y, z, w]."
        )
    norm = float(np.linalg.norm(values))
    if norm <= 1e-12:
        raise UaibotDistanceBackendError(
            "Orientacao quaternaria do obstaculo possui norma nula."
        )
    qx, qy, qz, qw = values / norm
    return np.array(
        (
            (1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)),
            (2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)),
            (2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)),
        ),
        dtype=float,
    )


def _homogeneous_transform(
    center: Sequence[float],
    orientation: Sequence[float] | Sequence[Sequence[float]] | None = None,
) -> np.ndarray:
    position = np.asarray(center, dtype=float).reshape(-1)
    if position.size != 3 or not np.all(np.isfinite(position)):
        raise UaibotDistanceBackendError(
            "Centro do obstaculo deve conter tres valores finitos."
        )
    transform = np.eye(4, dtype=float)
    transform[:3, 3] = position
    if orientation is not None:
        orient_arr = np.asarray(orientation, dtype=float)
        if orient_arr.shape == (3, 3):
            if not np.all(np.isfinite(orient_arr)):
                raise UaibotDistanceBackendError(
                    "Matriz de rotacao do obstaculo contem valores nao finitos."
                )
            transform[:3, :3] = orient_arr
        elif orient_arr.reshape(-1).size == 4:
            transform[:3, :3] = _rotation_matrix_from_quaternion(orient_arr)
        else:
            raise UaibotDistanceBackendError(
                "orientation deve ser matriz 3x3 ou quaternion [x, y, z, w]."
            )
    return transform


def _compute_dist_safe(
    distance_utils: Any,
    first_obj: Any,
    second_obj: Any,
    *,
    p_a_init: np.ndarray | None,
    fallback_center: np.ndarray,
    tolerance: float,
    max_iterations: int,
    h: float,
    eps: float,
    mode: str,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Chama ``Utils.compute_dist`` com protecao contra NaN axial de cilindros."""

    compute_distance = getattr(distance_utils, "compute_dist", None)
    if not callable(compute_distance):
        raise UaibotDistanceBackendError(
            "UAIbot nao expoe Utils.compute_dist."
        )

    seeds: list[np.ndarray | None] = [
        p_a_init.reshape(3, 1)
        if p_a_init is not None
        else (fallback_center + _OFF_AXIS_SEED_PRIMARY).reshape(3, 1),
        (fallback_center + _OFF_AXIS_SEED_FALLBACK).reshape(3, 1),
        None,
    ]
    last_error: Exception | None = None
    for seed in seeds:
        try:
            result = compute_distance(
                first_obj,
                second_obj,
                p_a_init=seed,
                tol=float(tolerance),
                no_iter_max=int(max_iterations),
                h=float(h),
                eps=float(eps),
                mode=mode,
            )
        except Exception as error:
            last_error = error
            continue
        if not isinstance(result, (tuple, list)) or len(result) != 4:
            raise UaibotDistanceBackendError(
                "Utils.compute_dist deve retornar quatro valores "
                "(p_a, p_b, distance, hist_error)."
            )
        pa, pb, dist, _history = result
        p1 = np.asarray(pa, dtype=float).reshape(-1)
        p2 = np.asarray(pb, dtype=float).reshape(-1)
        d_val = float(dist)
        if (
            p1.size == 3
            and p2.size == 3
            and np.all(np.isfinite(p1))
            and np.all(np.isfinite(p2))
            and math.isfinite(d_val)
            and d_val >= 0.0
        ):
            return p1, p2, d_val
    if last_error is not None:
        raise UaibotDistanceBackendError(
            f"Falha ao calcular distancia UAIbot: {last_error}"
        ) from last_error
    raise UaibotDistanceBackendError(
        "Utils.compute_dist retornou pontos ou distancia nao finitos apos retries."
    )


class UaibotCollisionSceneCache:
    """Cache por ciclo de DH, Jacobianos e primitivas UAIbot do robo.

    Evita recomputar ``robot.jac_geo(q, 'dh')`` e ``primitive.copy()`` para
    cada familia de CBF (autocolisao, mesa, cubo, caixa) no mesmo instante
    ``q``. Deve ser sincronizado via ``sync_attached_transforms()`` sempre que
    a abertura da garra RG2 atualizar ``link.col_objects``.
    """

    def __init__(self, robot: Any) -> None:
        self.robot = robot
        self.reusable_by_link: list[list[Any]] = []
        self.attached_by_link: list[list[np.ndarray]] = []
        self.world_centers_by_link: list[list[np.ndarray]] = []
        self._cached_q: np.ndarray | None = None
        self._cached_jacs: list[np.ndarray] | None = None
        self._cached_dhs: list[np.ndarray] | None = None
        self._warm_points: dict[str, dict[str, np.ndarray]] = {}
        self.rebuild()

    def rebuild(self) -> None:
        """Reconstroi as copias reutilizaveis a partir de ``robot.links``."""

        links = getattr(self.robot, "links", None)
        if links is None or len(links) == 0:
            raise UaibotDistanceBackendError(
                "Modelo UAIbot nao possui elos configurados."
            )
        self.reusable_by_link = []
        self.attached_by_link = []
        self.world_centers_by_link = []
        for link_index, link in enumerate(links):
            link_copies: list[Any] = []
            link_attached: list[np.ndarray] = []
            link_centers: list[np.ndarray] = []
            for object_index, item in enumerate(link.col_objects):
                try:
                    primitive, attached = item
                    attached_array = np.asarray(attached, dtype=float)
                    if attached_array.shape != (4, 4) or not np.all(
                        np.isfinite(attached_array)
                    ):
                        raise ValueError("transformacao anexada invalida")
                    link_copies.append(primitive.copy())
                    link_attached.append(attached_array.copy())
                    link_centers.append(np.zeros(3, dtype=float))
                except Exception as error:
                    raise UaibotDistanceBackendError(
                        f"Primitiva invalida em link_{link_index}_obj_{object_index}: {error}"
                    ) from error
            self.reusable_by_link.append(link_copies)
            self.attached_by_link.append(link_attached)
            self.world_centers_by_link.append(link_centers)
        self.invalidate_configuration()

    def sync_attached_transforms(self) -> None:
        """Sincroniza transformacoes locais apos mudanca de abertura da RG2."""

        links = getattr(self.robot, "links", None)
        if links is None or len(links) != len(self.reusable_by_link):
            self.rebuild()
            return
        for link_index, link in enumerate(links):
            if len(link.col_objects) != len(self.reusable_by_link[link_index]):
                self.rebuild()
                return
            for object_index, (_primitive, attached) in enumerate(link.col_objects):
                attached_array = np.asarray(attached, dtype=float)
                if attached_array.shape != (4, 4) or not np.all(
                    np.isfinite(attached_array)
                ):
                    raise UaibotDistanceBackendError(
                        f"Transformacao anexada invalida em link_{link_index}_obj_{object_index}."
                    )
                self.attached_by_link[link_index][object_index] = attached_array.copy()
        self.invalidate_configuration()

    def invalidate_configuration(self) -> None:
        """Forca reavaliacao de DH e ``set_ani_frame`` na proxima consulta."""

        self._cached_q = None
        self._cached_jacs = None
        self._cached_dhs = None

    def clear_warm_start(self, cache_key: str | None = None) -> None:
        if cache_key is None:
            self._warm_points.clear()
        else:
            self._warm_points.pop(str(cache_key), None)

    def get_warm_point(self, cache_key: str, pair_id: str) -> np.ndarray | None:
        return self._warm_points.get(cache_key, {}).get(pair_id)

    def set_warm_point(
        self, cache_key: str, pair_id: str, point: np.ndarray
    ) -> None:
        bucket = self._warm_points.setdefault(cache_key, {})
        bucket[pair_id] = point.copy()

    def ensure_updated(
        self,
        configuration: Sequence[float],
    ) -> tuple[list[np.ndarray], list[np.ndarray]]:
        """Atualiza DH/Jacobianos e poses das primitivas uma unica vez por ``q``."""

        positions = np.asarray(configuration, dtype=float).reshape(-1)
        if positions.size != len(self.reusable_by_link) or not np.all(
            np.isfinite(positions)
        ):
            raise UaibotDistanceBackendError(
                "Configuracao articular invalida para o cache UAIbot."
            )
        if (
            self._cached_q is not None
            and self._cached_jacs is not None
            and self._cached_dhs is not None
            and np.array_equal(positions, self._cached_q)
        ):
            return self._cached_jacs, self._cached_dhs

        try:
            jacobians, dh_transforms = self.robot.jac_geo(
                positions, "dh", mode="python"
            )
        except Exception as error:
            raise UaibotDistanceBackendError(
                f"Falha na cinematica DH do cache UAIbot: {error}"
            ) from error
        if len(jacobians) != len(self.reusable_by_link) or len(
            dh_transforms
        ) != len(self.reusable_by_link):
            raise UaibotDistanceBackendError(
                "Quantidade de frames ou Jacobianos DH invalida."
            )

        jacs_np: list[np.ndarray] = []
        dhs_np: list[np.ndarray] = []
        for link_index, link_objs in enumerate(self.reusable_by_link):
            dh = np.asarray(dh_transforms[link_index], dtype=float)
            jac = np.asarray(jacobians[link_index], dtype=float)
            if dh.shape != (4, 4) or not np.all(np.isfinite(dh)):
                raise UaibotDistanceBackendError(
                    f"Frame DH invalido no elo {link_index}."
                )
            if jac.shape != (6, positions.size) or not np.all(np.isfinite(jac)):
                raise UaibotDistanceBackendError(
                    f"Jacobiano DH invalido no elo {link_index}."
                )
            jacs_np.append(jac)
            dhs_np.append(dh)
            for object_index, primitive_copy in enumerate(link_objs):
                world = dh @ self.attached_by_link[link_index][object_index]
                primitive_copy.set_ani_frame(world)
                # Evita crescimento ilimitado do historico de animacao em execucao longa.
                frames = getattr(primitive_copy, "_frames", None)
                if isinstance(frames, list) and len(frames) > 1:
                    primitive_copy._frames = frames[-1:]
                self.world_centers_by_link[link_index][object_index] = (
                    world[:3, 3].copy()
                )

        self._cached_q = positions.copy()
        self._cached_jacs = jacs_np
        self._cached_dhs = dhs_np
        return jacs_np, dhs_np


def _evaluate_robot_against_obstacle(
    cache: UaibotCollisionSceneCache,
    configuration: Sequence[float],
    obstacle_object: Any,
    *,
    distance_utils: Any,
    config: UaibotDistanceConfig,
    label_suffix: str,
    cache_key: str,
    excluded_pair_labels: Sequence[str] = (),
) -> tuple[np.ndarray, np.ndarray, tuple[str, ...], np.ndarray, np.ndarray, float]:
    start = time.perf_counter()
    jacs_np, dhs_np = cache.ensure_updated(configuration)
    resolved_mode, eff_h, eff_eps, tolerance, max_iterations = (
        config.effective_params()
    )
    excluded = frozenset(str(label) for label in excluded_pair_labels)
    n_joints = jacs_np[0].shape[1]

    distances: list[float] = []
    jacobian_rows: list[np.ndarray] = []
    first_witnesses: list[np.ndarray] = []
    second_witnesses: list[np.ndarray] = []
    labels: list[str] = []

    for link_index, link_objs in enumerate(cache.reusable_by_link):
        dh_pos = dhs_np[link_index][:3, 3]
        link_jac = jacs_np[link_index]
        for object_index, primitive_copy in enumerate(link_objs):
            pair_id = f"link_{link_index}_obj_{object_index}"
            label = f"{pair_id}__{label_suffix}"
            if pair_id in excluded or label in excluded:
                continue
            warm = cache.get_warm_point(cache_key, pair_id)
            world_center = cache.world_centers_by_link[link_index][object_index]
            p1, p2, d_val = _compute_dist_safe(
                distance_utils,
                primitive_copy,
                obstacle_object,
                p_a_init=warm,
                fallback_center=world_center,
                tolerance=tolerance,
                max_iterations=max_iterations,
                h=eff_h,
                eps=eff_eps,
                mode=resolved_mode,
            )
            if d_val > 1e-9:
                cache.set_warm_point(cache_key, pair_id, p1)
                point_jac = (
                    link_jac[:3, :] - _skew(p1 - dh_pos) @ link_jac[3:6, :]
                )
                # Gradiente diferenciavel exato: (p_a - p_b)^T J_{p_a} / d
                dist_jac = ((p1 - p2).reshape(1, 3) @ point_jac / d_val).reshape(-1)
            else:
                dist_jac = np.zeros(n_joints, dtype=float)
            if not np.all(np.isfinite(dist_jac)):
                raise UaibotDistanceBackendError(
                    f"Jacobiano de distancia nao finito para {label}."
                )
            distances.append(d_val)
            jacobian_rows.append(dist_jac)
            first_witnesses.append(p1.copy())
            second_witnesses.append(p2.copy())
            labels.append(label)

    if not distances:
        raise UaibotDistanceBackendError(
            "O modelo nao possui primitivas de colisao selecionadas."
        )
    elapsed = time.perf_counter() - start
    return (
        np.asarray(distances, dtype=float),
        np.vstack(jacobian_rows),
        tuple(labels),
        np.vstack(first_witnesses),
        np.vstack(second_witnesses),
        elapsed,
    )


def evaluate_uaibot_cylinder_obstacle_distances(
    robot_or_cache: Any,
    configuration: Sequence[float],
    *,
    center_xy: Sequence[float],
    radius: float,
    height: float,
    uaibot_module: Any,
    config: UaibotDistanceConfig | None = None,
    geometry_source: str = UAIBOT_DISTANCE_GEOMETRY_SOURCE,
    cache_key: str = "cylinder",
) -> CylinderObstacleDistances:
    """Avalia distancias diferenciaveis UAIbot entre o robo e o cilindro vertical."""

    center = np.asarray(center_xy, dtype=float).reshape(-1)
    if center.size != 2 or not np.all(np.isfinite(center)):
        raise UaibotDistanceBackendError(
            "center_xy deve conter dois valores finitos."
        )
    if not math.isfinite(radius) or float(radius) <= 0.0:
        raise UaibotDistanceBackendError("radius deve ser finito e positivo.")
    if not math.isfinite(height) or float(height) <= 0.0:
        raise UaibotDistanceBackendError("height deve ser finito e positivo.")

    cache = (
        robot_or_cache
        if isinstance(robot_or_cache, UaibotCollisionSceneCache)
        else UaibotCollisionSceneCache(robot_or_cache)
    )
    active_config = UaibotDistanceConfig() if config is None else config
    obstacle_htm = _homogeneous_transform(
        (float(center[0]), float(center[1]), 0.5 * float(height))
    )
    cylinder_obj = uaibot_module.Cylinder(
        htm=obstacle_htm,
        radius=float(radius),
        height=float(height),
    )
    distances, jacobian, labels, w1, w2, elapsed = _evaluate_robot_against_obstacle(
        cache,
        configuration,
        cylinder_obj,
        distance_utils=uaibot_module.Utils,
        config=active_config,
        label_suffix="cylinder",
        cache_key=cache_key,
    )
    return CylinderObstacleDistances(
        distances=distances,
        jacobian=jacobian,
        pair_labels=labels,
        first_witness_points=w1,
        second_witness_points=w2,
        geometry_source=str(geometry_source),
        evaluation_time=elapsed,
    )


def evaluate_uaibot_box_obstacle_distances(
    robot_or_cache: Any,
    configuration: Sequence[float],
    *,
    center: Sequence[float],
    size: Sequence[float],
    uaibot_module: Any,
    config: UaibotDistanceConfig | None = None,
    orientation: Sequence[float] | Sequence[Sequence[float]] | None = None,
    excluded_pair_labels: Sequence[str] = (),
    geometry_source: str = UAIBOT_DISTANCE_GEOMETRY_SOURCE,
    cache_key: str = "cube",
) -> BoxObstacleDistances:
    """Avalia distancias diferenciaveis UAIbot entre o robo e uma caixa (cubo/drop_box)."""

    dims = np.asarray(size, dtype=float).reshape(-1)
    if dims.size != 3 or not np.all(np.isfinite(dims)) or np.any(dims <= 0.0):
        raise UaibotDistanceBackendError(
            "size deve conter tres dimensoes finitas e positivas."
        )

    cache = (
        robot_or_cache
        if isinstance(robot_or_cache, UaibotCollisionSceneCache)
        else UaibotCollisionSceneCache(robot_or_cache)
    )
    active_config = UaibotDistanceConfig() if config is None else config
    obstacle_htm = _homogeneous_transform(center, orientation=orientation)
    box_obj = uaibot_module.Box(
        htm=obstacle_htm,
        width=float(dims[0]),
        depth=float(dims[1]),
        height=float(dims[2]),
    )
    distances, jacobian, labels, w1, w2, elapsed = _evaluate_robot_against_obstacle(
        cache,
        configuration,
        box_obj,
        distance_utils=uaibot_module.Utils,
        config=active_config,
        label_suffix="cube",
        cache_key=cache_key,
        excluded_pair_labels=excluded_pair_labels,
    )
    return BoxObstacleDistances(
        distances=distances,
        jacobian=jacobian,
        pair_labels=labels,
        first_witness_points=w1,
        second_witness_points=w2,
        geometry_source=str(geometry_source),
        evaluation_time=elapsed,
    )


def evaluate_uaibot_self_collision_distances(
    robot_or_cache: Any,
    configuration: Sequence[float],
    *,
    distance_utils: Any,
    config: UaibotDistanceConfig | None = None,
    geometry_source: str = UAIBOT_DISTANCE_GEOMETRY_SOURCE,
    excluded_pair_labels: Sequence[str] = (),
) -> SelfCollisionDistances:
    """Avalia autocolisao nao adjacente reutilizando o cache compartilhado UAIbot."""

    start = time.perf_counter()
    cache = (
        robot_or_cache
        if isinstance(robot_or_cache, UaibotCollisionSceneCache)
        else UaibotCollisionSceneCache(robot_or_cache)
    )
    active_config = UaibotDistanceConfig() if config is None else config
    resolved_mode, eff_h, eff_eps, tolerance, max_iterations = (
        active_config.effective_params()
    )
    jacs_np, dhs_np = cache.ensure_updated(configuration)
    excluded = frozenset(str(label) for label in excluded_pair_labels)
    if any(not label for label in excluded):
        raise UaibotDistanceBackendError(
            "Rotulos de pares excluidos nao podem ser vazios."
        )

    n_links = len(cache.reusable_by_link)
    n_joints = jacs_np[0].shape[1]
    distances: list[float] = []
    jacobian_rows: list[np.ndarray] = []
    first_witnesses: list[np.ndarray] = []
    second_witnesses: list[np.ndarray] = []
    labels: list[str] = []

    for first_link in range(n_links):
        first_dh_pos = dhs_np[first_link][:3, 3]
        first_jac = jacs_np[first_link]
        for second_link in range(first_link + 2, n_links):
            second_dh_pos = dhs_np[second_link][:3, 3]
            second_jac = jacs_np[second_link]
            for first_obj_idx, first_prim in enumerate(
                cache.reusable_by_link[first_link]
            ):
                first_center = cache.world_centers_by_link[first_link][first_obj_idx]
                for second_obj_idx, second_prim in enumerate(
                    cache.reusable_by_link[second_link]
                ):
                    pair_label = (
                        f"link_{first_link}_obj_{first_obj_idx}__"
                        f"link_{second_link}_obj_{second_obj_idx}"
                    )
                    if pair_label in excluded:
                        continue
                    warm = cache.get_warm_point("self_collision", pair_label)
                    p1, p2, d_val = _compute_dist_safe(
                        distance_utils,
                        first_prim,
                        second_prim,
                        p_a_init=warm,
                        fallback_center=first_center,
                        tolerance=tolerance,
                        max_iterations=max_iterations,
                        h=eff_h,
                        eps=eff_eps,
                        mode=resolved_mode,
                    )
                    if d_val > 1e-9:
                        cache.set_warm_point("self_collision", pair_label, p1)
                        p1_jac = (
                            first_jac[:3, :]
                            - _skew(p1 - first_dh_pos) @ first_jac[3:6, :]
                        )
                        p2_jac = (
                            second_jac[:3, :]
                            - _skew(p2 - second_dh_pos) @ second_jac[3:6, :]
                        )
                        dist_jac = (
                            (p1 - p2).reshape(1, 3) @ (p1_jac - p2_jac) / d_val
                        ).reshape(-1)
                    else:
                        dist_jac = np.zeros(n_joints, dtype=float)
                    if not np.all(np.isfinite(dist_jac)):
                        raise UaibotDistanceBackendError(
                            f"Jacobiano de autocolisao nao finito para {pair_label}."
                        )
                    distances.append(d_val)
                    jacobian_rows.append(dist_jac)
                    first_witnesses.append(p1.copy())
                    second_witnesses.append(p2.copy())
                    labels.append(pair_label)

    if not distances:
        raise UaibotDistanceBackendError(
            "UAIbot nao retornou pares nao adjacentes de colisao."
        )
    return SelfCollisionDistances(
        distances=np.asarray(distances, dtype=float),
        jacobian=np.vstack(jacobian_rows),
        pair_labels=tuple(labels),
        first_witness_points=np.vstack(first_witnesses),
        second_witness_points=np.vstack(second_witnesses),
        geometry_source=str(geometry_source),
        evaluation_time=time.perf_counter() - start,
    )
