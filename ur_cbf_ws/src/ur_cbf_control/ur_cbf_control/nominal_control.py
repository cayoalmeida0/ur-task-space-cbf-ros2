"""Nucleo matematico do controlador cartesiano nominal de posicao."""

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np


class NominalControlError(ValueError):
    """Indica entrada invalida ou falha numerica no controle nominal."""


@dataclass(frozen=True)
class PositionControlResult:
    """Resultado validado de uma iteracao do controle cartesiano."""

    controller_velocity: tuple[float, ...]
    model_velocity: tuple[float, ...]
    cartesian_velocity: tuple[float, ...]
    error: tuple[float, ...]
    error_norm: float
    cartesian_saturated: bool
    joint_saturated: bool


def _finite_vector(values: Sequence[float], label: str) -> np.ndarray:
    vector = np.asarray(values, dtype=float).reshape(-1)
    if vector.size == 0:
        raise NominalControlError(f"{label} esta vazio.")
    if not np.all(np.isfinite(vector)):
        raise NominalControlError(f"{label} contem NaN ou infinito.")
    return vector


def _unique_names(names: Sequence[str], label: str) -> tuple[str, ...]:
    normalized = tuple(str(name) for name in names)
    if not normalized:
        raise NominalControlError(f"{label} esta vazio.")
    if any(not name for name in normalized):
        raise NominalControlError(f"{label} contem nome vazio.")
    if len(set(normalized)) != len(normalized):
        raise NominalControlError(f"{label} contem nomes duplicados.")
    return normalized


def reorder_vector(
    values: Sequence[float],
    source_names: Sequence[str],
    target_names: Sequence[str],
) -> tuple[float, ...]:
    """Reordena um vetor usando nomes, sem assumir a ordem das juntas."""

    source = _unique_names(source_names, "Nomes de origem")
    target = _unique_names(target_names, "Nomes de destino")
    vector = _finite_vector(values, "Vetor a reordenar")
    if vector.size != len(source):
        raise NominalControlError(
            "Dimensao do vetor difere da quantidade de nomes de origem."
        )
    if set(source) != set(target):
        missing = sorted(set(target) - set(source))
        extra = sorted(set(source) - set(target))
        details = []
        if missing:
            details.append("ausentes=" + ",".join(missing))
        if extra:
            details.append("extras=" + ",".join(extra))
        raise NominalControlError(
            "Conjuntos de juntas incompativeis: " + "; ".join(details)
        )
    source_index = {name: index for index, name in enumerate(source)}
    return tuple(float(vector[source_index[name]]) for name in target)


def limit_vector_norm(
    values: Sequence[float],
    max_norm: float,
) -> tuple[np.ndarray, bool]:
    """Limita a norma euclidiana preservando a direcao do vetor."""

    vector = _finite_vector(values, "Vetor")
    if not math.isfinite(max_norm) or max_norm <= 0.0:
        raise NominalControlError("Limite de norma deve ser finito e positivo.")
    norm = float(np.linalg.norm(vector))
    if norm <= max_norm:
        return vector, False
    return vector * (max_norm / norm), True


def limit_task_velocity(
    values: Sequence[float],
    max_linear_speed: float,
    *,
    max_angular_speed: float | None = None,
) -> tuple[np.ndarray, bool]:
    """Limita velocidade de tarefa com saturacao combinada (padrao) ou separada.

    Quando ``max_angular_speed`` e ``None``, aplica ``limit_vector_norm`` sobre
    todo o vetor (comportamento padrao preservado). Quando ``max_angular_speed``
    e positivo e o vetor possui mais de tres componentes (ex.: ``[v; omega]``),
    satura translacao (m/s) e rotacao (rad/s) independentemente.
    """

    if max_angular_speed is None:
        return limit_vector_norm(values, max_linear_speed)
    if not math.isfinite(max_angular_speed) or max_angular_speed <= 0.0:
        raise NominalControlError(
            "Limite angular deve ser finito e positivo."
        )
    vector = _finite_vector(values, "Vetor")
    if vector.size <= 3:
        return limit_vector_norm(vector, max_linear_speed)
    linear, linear_saturated = limit_vector_norm(vector[:3], max_linear_speed)
    angular, angular_saturated = limit_vector_norm(
        vector[3:],
        max_angular_speed,
    )
    return (
        np.concatenate((linear, angular)),
        bool(linear_saturated or angular_saturated),
    )


def damped_least_squares(
    jacobian: Sequence[Sequence[float]],
    task_velocity: Sequence[float],
    damping: float,
) -> np.ndarray:
    """Resolve J*qdot=v pela inversa de minimo quadrado amortecida."""

    matrix = np.asarray(jacobian, dtype=float)
    velocity = _finite_vector(task_velocity, "Velocidade da tarefa")
    if matrix.ndim != 2 or matrix.shape[0] == 0 or matrix.shape[1] == 0:
        raise NominalControlError("Jacobiano deve ser uma matriz bidimensional.")
    if matrix.shape[0] != velocity.size:
        raise NominalControlError(
            "Numero de linhas do Jacobiano difere da dimensao da tarefa."
        )
    if not np.all(np.isfinite(matrix)):
        raise NominalControlError("Jacobiano contem NaN ou infinito.")
    if not math.isfinite(damping) or damping <= 0.0:
        raise NominalControlError("Amortecimento deve ser finito e positivo.")

    regularized = matrix @ matrix.T + (damping**2) * np.eye(matrix.shape[0])
    try:
        solution = matrix.T @ np.linalg.solve(regularized, velocity)
    except np.linalg.LinAlgError as error:
        raise NominalControlError(
            f"Falha ao resolver a inversa amortecida: {error}"
        ) from error
    if not np.all(np.isfinite(solution)):
        raise NominalControlError("Solucao articular contem NaN ou infinito.")
    return solution.reshape(-1)


def rotation_error(
    current_rotation: Sequence[Sequence[float]],
    target_rotation: Sequence[Sequence[float]],
) -> np.ndarray:
    """Retorna o erro de orientacao ``e_R`` para o controle de pose.

    A convencao e ``e_R = 1/2 vee(R_d R^T - R R_d^T)``. Ela e localmente
    equivalente ao erro angular do frame atual para o frame desejado e evita
    introduzir uma parametrizacao singular por angulos de Euler.
    """

    current = np.asarray(current_rotation, dtype=float)
    target = np.asarray(target_rotation, dtype=float)
    if current.shape != (3, 3) or target.shape != (3, 3):
        raise NominalControlError("Rotacoes devem ser matrizes 3x3.")
    if not np.all(np.isfinite(current)) or not np.all(np.isfinite(target)):
        raise NominalControlError("Rotacoes contem NaN ou infinito.")
    skew = target @ current.T - current @ target.T
    return 0.5 * np.array((skew[2, 1], skew[0, 2], skew[1, 0]), dtype=float)


def rotation_error_log(
    current_rotation: Sequence[Sequence[float]],
    target_rotation: Sequence[Sequence[float]],
) -> np.ndarray:
    """Retorna o erro angular geodesico ``log(R_d R^T)^v = theta * u`` em SO(3).

    Coincide localmente com ``rotation_error`` para angulos pequenos
    (``theta u = sin(theta) u + O(theta^3)``), mas evita o desaparecimento
    antipodal ``sin(pi) = 0`` proximo de 180 graus (por exemplo, ``yaw=+pi/2``
    a partir da pose inicial horizontal da RG2).
    """

    current = np.asarray(current_rotation, dtype=float)
    target = np.asarray(target_rotation, dtype=float)
    if current.shape != (3, 3) or target.shape != (3, 3):
        raise NominalControlError("Rotacoes devem ser matrizes 3x3.")
    if not np.all(np.isfinite(current)) or not np.all(np.isfinite(target)):
        raise NominalControlError("Rotacoes contem NaN ou infinito.")

    relative = target @ current.T
    cos_theta = 0.5 * (float(np.trace(relative)) - 1.0)
    cos_theta = min(1.0, max(-1.0, cos_theta))
    theta = math.acos(cos_theta)

    skew = relative - relative.T
    vee = 0.5 * np.array((skew[2, 1], skew[0, 2], skew[1, 0]), dtype=float)

    if theta < 1e-6:
        return vee

    sin_theta = math.sin(theta)
    if sin_theta > 1e-5:
        return vee * (theta / sin_theta)

    # Proximo de theta = pi, extrai o eixo de rotacao da coluna de maior norma
    # de (R_rel + I) / 2, preservando sinal consistente com ``vee`` quando possivel.
    sym = 0.5 * (relative + np.eye(3))
    col_norms = np.linalg.norm(sym, axis=0)
    best_col = int(np.argmax(col_norms))
    if col_norms[best_col] > 1e-12:
        axis = sym[:, best_col] / col_norms[best_col]
    else:
        axis = np.array((1.0, 0.0, 0.0), dtype=float)
    if float(np.dot(axis, vee)) < 0.0:
        axis = -axis
    return axis * theta


def saturate_joint_velocity(
    values: Sequence[float],
    max_abs_velocity: float | Sequence[float],
) -> tuple[np.ndarray, bool]:
    """Aplica limites simetricos escalares ou individuais por junta."""

    vector = _finite_vector(values, "Velocidade articular")
    limits = np.asarray(max_abs_velocity, dtype=float).reshape(-1)
    if limits.size == 1:
        limits = np.full(vector.size, float(limits[0]))
    if limits.size != vector.size:
        raise NominalControlError(
            "Quantidade de limites difere da dimensao da velocidade articular."
        )
    if not np.all(np.isfinite(limits)) or np.any(limits <= 0.0):
        raise NominalControlError(
            "Limites articulares devem ser finitos e positivos."
        )
    saturated = np.clip(vector, -limits, limits)
    changed = not np.allclose(saturated, vector, rtol=0.0, atol=1e-15)
    return saturated, changed


def compute_position_control(
    *,
    error: Sequence[float],
    translational_jacobian: Sequence[Sequence[float]] | None = None,
    task_jacobian: Sequence[Sequence[float]] | None = None,
    model_joint_names: Sequence[str],
    controller_joint_names: Sequence[str],
    gains: float | Sequence[float],
    damping: float,
    max_cartesian_speed: float,
    max_abs_joint_velocity: float | Sequence[float],
    max_angular_speed: float | None = None,
) -> PositionControlResult:
    """Calcula qdot nominal e o organiza na ordem exigida pelo controlador."""

    error_vector = _finite_vector(error, "Erro cartesiano")
    model_names = _unique_names(model_joint_names, "Juntas do modelo")
    controller_names = _unique_names(
        controller_joint_names,
        "Juntas do controlador",
    )
    if set(model_names) != set(controller_names):
        reorder_vector(
            np.zeros(len(model_names)),
            model_names,
            controller_names,
        )

    gain_vector = np.asarray(gains, dtype=float).reshape(-1)
    if gain_vector.size == 1:
        gain_vector = np.full(error_vector.size, float(gain_vector[0]))
    if gain_vector.size != error_vector.size:
        raise NominalControlError(
            "Quantidade de ganhos difere da dimensao do erro cartesiano."
        )
    if not np.all(np.isfinite(gain_vector)) or np.any(gain_vector <= 0.0):
        raise NominalControlError("Ganhos devem ser finitos e positivos.")

    desired_cartesian = gain_vector * error_vector
    cartesian_velocity, cartesian_saturated = limit_task_velocity(
        desired_cartesian,
        max_cartesian_speed,
        max_angular_speed=max_angular_speed,
    )
    if task_jacobian is None:
        if translational_jacobian is None:
            raise NominalControlError(
                "Informe translational_jacobian ou task_jacobian."
            )
        task_jacobian = translational_jacobian
    model_velocity = damped_least_squares(
        task_jacobian,
        cartesian_velocity,
        damping,
    )
    if model_velocity.size != len(model_names):
        raise NominalControlError(
            "Numero de colunas do Jacobiano difere da quantidade de juntas do modelo."
        )
    model_velocity, joint_saturated = saturate_joint_velocity(
        model_velocity,
        max_abs_joint_velocity,
    )
    controller_velocity = reorder_vector(
        model_velocity,
        model_names,
        controller_names,
    )
    return PositionControlResult(
        controller_velocity=controller_velocity,
        model_velocity=tuple(float(value) for value in model_velocity),
        cartesian_velocity=tuple(float(value) for value in cartesian_velocity),
        error=tuple(float(value) for value in error_vector),
        error_norm=float(np.linalg.norm(error_vector)),
        cartesian_saturated=cartesian_saturated,
        joint_saturated=joint_saturated,
    )
