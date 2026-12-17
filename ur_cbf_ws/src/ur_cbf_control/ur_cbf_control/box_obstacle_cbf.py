"""CBF diferencial para um obstáculo prismático orientado (caixa/cubo).

O obstáculo (cubo da tarefa ou caixa de depósito) é avaliado contra as
primitivas geométricas exatas do robô via backend UAIbot
(``uaibot_distance_backend.evaluate_uaibot_box_obstacle_distances``).
As distâncias e Jacobianos resultantes alimentam a restrição diferencial
``J_d qdot >= -gamma (d - d_safe)``.

Os quatro volumes móveis das falanges e pontas da RG2 podem ser excluidos por
configuracao somente na janela final, pois o contato lateral dessas partes com
o cubo e intencional na pega. A palma, os punhos e o braço continuam
protegidos.
"""

from dataclasses import dataclass
import math

import numpy as np


class BoxObstacleCbfError(RuntimeError):
    """Indica geometria ou parametros invalidos do obstaculo em caixa."""


@dataclass(frozen=True)
class BoxObstacleDistances:
    """Distancias assinadas entre primitivas do robo e a caixa."""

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
class BoxObstacleCbfConstraints:
    """Restricoes ``matrix @ qdot >= lower_bound`` da caixa."""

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


def formulate_box_obstacle_cbf(
    distances: BoxObstacleDistances,
    *,
    safe_distance: float,
    gain: float,
) -> BoxObstacleCbfConstraints:
    """Formula uma CBF de primeira ordem para as distancias avaliadas."""

    if not math.isfinite(safe_distance) or safe_distance <= 0.0:
        raise BoxObstacleCbfError("safe_distance deve ser finita e positiva.")
    if not math.isfinite(gain) or gain <= 0.0:
        raise BoxObstacleCbfError("gain deve ser finito e positivo.")
    values = np.asarray(distances.distances, dtype=float).reshape(-1)
    matrix = np.asarray(distances.jacobian, dtype=float)
    if (
        matrix.ndim != 2
        or matrix.shape[0] != values.size
        or not np.all(np.isfinite(matrix))
    ):
        raise BoxObstacleCbfError("Jacobiano do obstaculo invalido.")
    if not np.all(np.isfinite(values)):
        raise BoxObstacleCbfError("Distancias do obstaculo nao finitas.")
    barrier = values - float(safe_distance)
    return BoxObstacleCbfConstraints(
        matrix=matrix.copy(),
        lower_bound=-float(gain) * barrier,
        barrier_values=barrier,
        distances=values.copy(),
        pair_labels=tuple(distances.pair_labels),
        first_witness_points=np.asarray(
            distances.first_witness_points, dtype=float
        ).copy(),
        second_witness_points=np.asarray(
            distances.second_witness_points, dtype=float
        ).copy(),
        safe_distance=float(safe_distance),
        gain=float(gain),
        geometry_source=str(distances.geometry_source),
        evaluation_time=float(distances.evaluation_time),
    )
