"""CBF diferencial para um obstáculo cilíndrico estático.

O obstáculo é descrito como um cilindro vertical finito avaliado contra as
primitivas geométricas exatas do robô via backend UAIbot
(``uaibot_distance_backend.evaluate_uaibot_cylinder_obstacle_distances``).
As distâncias e Jacobianos resultantes alimentam a restrição diferencial
``J_d qdot >= -gamma (d - d_safe)``.
"""

from dataclasses import dataclass
import math

import numpy as np


class CylinderObstacleCbfError(RuntimeError):
    """Indica geometria ou parâmetros inválidos do obstáculo cilíndrico."""


@dataclass(frozen=True)
class CylinderObstacleDistances:
    """Distâncias assinadas entre primitivas do robô e o cilindro."""

    distances: np.ndarray
    jacobian: np.ndarray
    pair_labels: tuple[str, ...]
    first_witness_points: np.ndarray
    second_witness_points: np.ndarray
    geometry_source: str
    evaluation_time: float = 0.0

    @property
    def count(self) -> int:
        return int(self.distances.size)

    @property
    def minimum_distance(self) -> float:
        return float(np.min(self.distances)) if self.count else math.inf


@dataclass(frozen=True)
class CylinderObstacleCbfConstraints:
    """Restrições ``matrix @ qdot >= lower_bound`` do obstáculo."""

    matrix: np.ndarray
    lower_bound: np.ndarray
    barrier_values: np.ndarray
    distances: np.ndarray
    pair_labels: tuple[str, ...]
    first_witness_points: np.ndarray
    second_witness_points: np.ndarray
    safe_distance: float
    gain: float
    geometry_source: str
    evaluation_time: float

    @property
    def count(self) -> int:
        return int(self.distances.size)

    @property
    def minimum_distance(self) -> float:
        return float(np.min(self.distances)) if self.count else math.inf

    @property
    def minimum_barrier(self) -> float:
        return float(np.min(self.barrier_values)) if self.count else math.inf

    def to_record(self) -> dict[str, object]:
        return {
            "geometry_source": self.geometry_source,
            "constraint_count": self.count,
            "safe_distance_m": self.safe_distance,
            "gain_per_s": self.gain,
            "minimum_distance_m": self.minimum_distance,
            "minimum_barrier_m": self.minimum_barrier,
            "closest_pair": (
                None
                if not self.count
                else self.pair_labels[int(np.argmin(self.distances))]
            ),
            "evaluation_time_s": self.evaluation_time,
        }


def formulate_cylinder_obstacle_cbf(
    distances: CylinderObstacleDistances,
    *,
    safe_distance: float,
    gain: float,
) -> CylinderObstacleCbfConstraints:
    """Formula a CBF de primeira ordem para as distâncias avaliadas."""

    if not math.isfinite(safe_distance) or safe_distance <= 0.0:
        raise CylinderObstacleCbfError("safe_distance deve ser finita e positiva.")
    if not math.isfinite(gain) or gain <= 0.0:
        raise CylinderObstacleCbfError("gain deve ser finito e positivo.")
    values = np.asarray(distances.distances, dtype=float).reshape(-1)
    matrix = np.asarray(distances.jacobian, dtype=float)
    if (
        matrix.ndim != 2
        or matrix.shape[0] != values.size
        or not np.all(np.isfinite(matrix))
    ):
        raise CylinderObstacleCbfError("Jacobiano do obstáculo inválido.")
    if not np.all(np.isfinite(values)):
        raise CylinderObstacleCbfError("Distâncias do obstáculo não finitas.")
    barrier = values - float(safe_distance)
    return CylinderObstacleCbfConstraints(
        matrix=matrix.copy(),
        lower_bound=-float(gain) * barrier,
        barrier_values=barrier,
        distances=values.copy(),
        pair_labels=tuple(distances.pair_labels),
        first_witness_points=np.asarray(distances.first_witness_points, dtype=float).copy(),
        second_witness_points=np.asarray(distances.second_witness_points, dtype=float).copy(),
        safe_distance=float(safe_distance),
        gain=float(gain),
        geometry_source=str(distances.geometry_source),
        evaluation_time=float(distances.evaluation_time),
    )
