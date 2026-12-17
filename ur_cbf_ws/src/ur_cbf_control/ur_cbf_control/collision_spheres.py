"""Esferas envolventes para os volumes de colisao do modelo UAIbot."""

from dataclasses import dataclass
import math
from typing import Any, Callable, Sequence

import numpy as np


class RobotCollisionSpheresError(ValueError):
    """Indica geometria de colisao invalida para witnesses visuais."""


@dataclass(frozen=True)
class RobotCollisionSpheres:
    """Centros, raios e identificadores das primitivas no frame base."""

    centers: np.ndarray
    radii: np.ndarray
    labels: tuple[str, ...]


def primitive_bounding_radius(primitive: Any) -> float:
    """Retorna o raio da esfera que envolve Ball, Cylinder ou Box."""

    primitive_type = type(primitive).__name__.lower()
    if primitive_type == "ball":
        radius = float(primitive.radius)
    elif primitive_type == "cylinder":
        radius = math.hypot(
            float(primitive.radius),
            0.5 * float(primitive.height),
        )
    elif primitive_type == "box":
        radius = 0.5 * math.sqrt(
            float(primitive.width) ** 2
            + float(primitive.depth) ** 2
            + float(primitive.height) ** 2
        )
    else:
        raise RobotCollisionSpheresError(
            f"Primitiva de colisao nao suportada: {type(primitive).__name__}."
        )
    if not math.isfinite(radius) or radius <= 0.0:
        raise RobotCollisionSpheresError(
            f"Raio envolvente invalido para {type(primitive).__name__}."
        )
    return radius


def evaluate_robot_collision_spheres(
    robot: Any,
    configuration: Sequence[float],
) -> RobotCollisionSpheres:
    """Transforma todos os proxies de colisao para o frame DH base."""

    positions = np.asarray(configuration, dtype=float).reshape(-1)
    links = getattr(robot, "links", None)
    if (
        links is None
        or positions.size != len(links)
        or not np.all(np.isfinite(positions))
    ):
        raise RobotCollisionSpheresError("Configuracao articular invalida.")

    try:
        _, dh_transforms = robot.jac_geo(positions, "dh", mode="python")
    except Exception as error:
        raise RobotCollisionSpheresError(
            f"Falha ao transformar volumes de colisao: {error}"
        ) from error
    if len(dh_transforms) != len(links):
        raise RobotCollisionSpheresError(
            "Numero de frames DH difere do numero de elos."
        )

    centers: list[np.ndarray] = []
    radii: list[float] = []
    labels: list[str] = []
    for link_index, link in enumerate(links):
        dh = np.asarray(dh_transforms[link_index], dtype=float)
        if dh.shape != (4, 4) or not np.all(np.isfinite(dh)):
            raise RobotCollisionSpheresError("Frame DH invalido.")
        for object_index, item in enumerate(link.col_objects):
            if len(item) != 2:
                raise RobotCollisionSpheresError(
                    f"Anexo invalido em link_{link_index}_obj_{object_index}."
                )
            primitive, attached = item
            attached_transform = np.asarray(attached, dtype=float)
            if (
                attached_transform.shape != (4, 4)
                or not np.all(np.isfinite(attached_transform))
            ):
                raise RobotCollisionSpheresError(
                    f"Transformacao invalida em link_{link_index}_obj_{object_index}."
                )
            world = dh @ attached_transform
            center = world[:3, 3]
            if not np.all(np.isfinite(center)):
                raise RobotCollisionSpheresError(
                    f"Centro invalido em link_{link_index}_obj_{object_index}."
                )
            centers.append(center.copy())
            radii.append(primitive_bounding_radius(primitive))
            labels.append(f"link_{link_index}_obj_{object_index}")

    if not centers:
        raise RobotCollisionSpheresError(
            "O modelo nao possui primitivas de colisao."
        )
    return RobotCollisionSpheres(
        centers=np.vstack(centers),
        radii=np.asarray(radii, dtype=float),
        labels=tuple(labels),
    )


def _primitive_frame_and_local_point(
    world_transform: Sequence[Sequence[float]],
    point: Sequence[float],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    transform = np.asarray(world_transform, dtype=float)
    if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
        raise RobotCollisionSpheresError("Transformacao da primitiva invalida.")
    target = np.asarray(point, dtype=float).reshape(-1)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise RobotCollisionSpheresError("Ponto de consulta invalido.")
    rotation = transform[:3, :3]
    center = transform[:3, 3]
    local = rotation.T @ (target - center)
    return rotation, center, local


def primitive_surface_signed_distance(
    primitive: Any,
    world_transform: Sequence[Sequence[float]],
    query_point: Sequence[float],
) -> float:
    """Retorna a distancia assinada exata do ponto a superficie da primitiva.

    Zero indica que ``query_point`` pertence exatamente a fronteira da
    primitiva (``Ball``, ``Cylinder`` orientado ou ``Box`` orientado).
    """

    _, _, local = _primitive_frame_and_local_point(world_transform, query_point)
    primitive_type = type(primitive).__name__.lower()
    if primitive_type == "ball":
        radius = float(primitive.radius)
        if not math.isfinite(radius) or radius <= 0.0:
            raise RobotCollisionSpheresError("Raio da esfera invalido.")
        return float(np.linalg.norm(local) - radius)

    if primitive_type == "cylinder":
        radius = float(primitive.radius)
        height = float(primitive.height)
        if (
            not math.isfinite(radius)
            or radius <= 0.0
            or not math.isfinite(height)
            or height <= 0.0
        ):
            raise RobotCollisionSpheresError("Dimensoes do cilindro invalidas.")
        half_height = 0.5 * height
        radial_gap = math.hypot(float(local[0]), float(local[1])) - radius
        axial_gap = abs(float(local[2])) - half_height
        outside = math.hypot(max(radial_gap, 0.0), max(axial_gap, 0.0))
        inside = min(max(radial_gap, axial_gap), 0.0)
        return float(outside + inside)

    if primitive_type == "box":
        dims = (
            float(primitive.width),
            float(primitive.depth),
            float(primitive.height),
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in dims):
            raise RobotCollisionSpheresError("Dimensoes da caixa invalidas.")
        half = 0.5 * np.asarray(dims, dtype=float)
        gap = np.abs(local) - half
        outside = float(np.linalg.norm(np.maximum(gap, 0.0)))
        inside = min(float(np.max(gap)), 0.0)
        return float(outside + inside)

    raise RobotCollisionSpheresError(
        f"Primitiva de colisao nao suportada: {type(primitive).__name__}."
    )


def _extract_primitive_geometry(
    primitive: Any,
) -> tuple[str, tuple[float, ...]]:
    primitive_type = type(primitive).__name__.lower()
    if primitive_type == "ball":
        radius = float(primitive.radius)
        if not math.isfinite(radius) or radius <= 0.0:
            raise RobotCollisionSpheresError("Raio da esfera invalido.")
        return "ball", (radius,)
    if primitive_type == "cylinder":
        radius = float(primitive.radius)
        height = float(primitive.height)
        if (
            not math.isfinite(radius)
            or radius <= 0.0
            or not math.isfinite(height)
            or height <= 0.0
        ):
            raise RobotCollisionSpheresError("Dimensoes do cilindro invalidas.")
        return "cylinder", (radius, 0.5 * height)
    if primitive_type == "box":
        dims = (
            float(primitive.width),
            float(primitive.depth),
            float(primitive.height),
        )
        if any(not math.isfinite(value) or value <= 0.0 for value in dims):
            raise RobotCollisionSpheresError("Dimensoes da caixa invalidas.")
        return "box", (0.5 * dims[0], 0.5 * dims[1], 0.5 * dims[2])
    raise RobotCollisionSpheresError(
        f"Primitiva de colisao nao suportada: {type(primitive).__name__}."
    )


def _project_local_primitive(
    primitive_type: str,
    params: tuple[float, ...],
    local: np.ndarray,
    *,
    surface_only: bool,
) -> np.ndarray:
    lx, ly, lz = float(local[0]), float(local[1]), float(local[2])
    if primitive_type == "ball":
        radius = params[0]
        norm = math.sqrt(lx * lx + ly * ly + lz * lz)
        if not surface_only and norm <= radius:
            return local
        if norm > 1e-12:
            scale = radius / norm
            return np.array((lx * scale, ly * scale, lz * scale), dtype=float)
        return np.array((radius, 0.0, 0.0), dtype=float)

    if primitive_type == "cylinder":
        radius, half_height = params
        rho = math.hypot(lx, ly)
        if rho >= radius or abs(lz) >= half_height:
            if rho > radius:
                scale = radius / rho
                px, py = lx * scale, ly * scale
            else:
                px, py = lx, ly
            pz = max(-half_height, min(half_height, lz))
            return np.array((px, py, pz), dtype=float)
        if not surface_only:
            return local
        radial_margin = radius - rho
        top_margin = half_height - lz
        bottom_margin = half_height + lz
        if radial_margin <= top_margin and radial_margin <= bottom_margin:
            if rho > 1e-12:
                scale = radius / rho
                return np.array((lx * scale, ly * scale, lz), dtype=float)
            return np.array((radius, 0.0, lz), dtype=float)
        if top_margin <= bottom_margin:
            return np.array((lx, ly, half_height), dtype=float)
        return np.array((lx, ly, -half_height), dtype=float)

    hx, hy, hz = params
    if abs(lx) >= hx or abs(ly) >= hy or abs(lz) >= hz:
        return np.array(
            (
                max(-hx, min(hx, lx)),
                max(-hy, min(hy, ly)),
                max(-hz, min(hz, lz)),
            ),
            dtype=float,
        )
    if not surface_only:
        return local
    mx, my, mz = hx - abs(lx), hy - abs(ly), hz - abs(lz)
    if mx <= my and mx <= mz:
        return np.array((hx if lx >= 0.0 else -hx, ly, lz), dtype=float)
    if my <= mz:
        return np.array((lx, hy if ly >= 0.0 else -hy, lz), dtype=float)
    return np.array((lx, ly, hz if lz >= 0.0 else -hz), dtype=float)


def closest_point_on_primitive(
    primitive: Any,
    world_transform: Sequence[Sequence[float]],
    target_point: Sequence[float],
    *,
    surface_only: bool = True,
) -> np.ndarray:
    """Projeta ``target_point`` sobre a primitiva exata no frame de mundo.

    Quando ``surface_only=True`` (padrao), mesmo pontos internos sao projetados
    sobre a face/superficie mais proxima da primitiva. Quando
    ``surface_only=False``, realiza a projecao euclidiana no conjunto convexo
    solido (retornando o proprio ponto se estiver no interior).
    """

    rotation, center, local = _primitive_frame_and_local_point(
        world_transform,
        target_point,
    )
    primitive_type, params = _extract_primitive_geometry(primitive)
    local_closest = _project_local_primitive(
        primitive_type,
        params,
        local,
        surface_only=surface_only,
    )
    return (center + rotation @ local_closest).copy()


def closest_witness_points_to_convex_obstacle(
    primitive: Any,
    world_transform: Sequence[Sequence[float]],
    *,
    project_obstacle_solid: Callable[[np.ndarray], np.ndarray],
    project_obstacle_surface: Callable[[np.ndarray], np.ndarray],
    max_iterations: int = 16,
    tolerance: float = 1e-6,
) -> tuple[np.ndarray, np.ndarray]:
    """Calcula o par de witness points exato nas superficies primitiva/obstaculo.

    Usa projecao alternada entre dois conjuntos convexos fechados (a primitiva
    real do robo e o obstaculo da cena). Em caso de intersecao ou toque,
    garante ambos os pontos sobre as respectivas superficies fisicas.
    """

    transform = np.asarray(world_transform, dtype=float)
    if transform.shape != (4, 4) or not np.all(np.isfinite(transform)):
        raise RobotCollisionSpheresError("Transformacao da primitiva invalida.")
    primitive_type, params = _extract_primitive_geometry(primitive)
    rotation = transform[:3, :3]
    rotation_t = rotation.T
    center = transform[:3, 3]
    tol_sq = float(tolerance) * float(tolerance)

    def _project_robot(target: np.ndarray, *, surface_only: bool) -> np.ndarray:
        local_closest = _project_local_primitive(
            primitive_type,
            params,
            rotation_t @ (target - center),
            surface_only=surface_only,
        )
        return center + rotation @ local_closest

    obstacle_point = project_obstacle_surface(center)
    robot_point = _project_robot(obstacle_point, surface_only=False)

    for _ in range(max_iterations):
        next_obstacle = project_obstacle_solid(robot_point)
        next_robot = _project_robot(next_obstacle, surface_only=False)
        do = next_obstacle - obstacle_point
        dr = next_robot - robot_point
        obstacle_point = next_obstacle
        robot_point = next_robot
        if (
            float(do[0] * do[0] + do[1] * do[1] + do[2] * do[2]) <= tol_sq
            and float(dr[0] * dr[0] + dr[1] * dr[1] + dr[2] * dr[2]) <= tol_sq
        ):
            break

    diff = robot_point - obstacle_point
    if float(diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2]) <= 1e-24:
        obstacle_seed = project_obstacle_surface(center)
        robot_point = _project_robot(obstacle_seed, surface_only=True)
        obstacle_point = project_obstacle_surface(robot_point)
        robot_point = _project_robot(obstacle_point, surface_only=True)

    return robot_point.copy(), obstacle_point.copy()
