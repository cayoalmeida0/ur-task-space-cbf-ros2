"""Adaptador entre o controlador ROS 2 e a cinemática do UAIbot."""

from dataclasses import dataclass
import math
from typing import Any, Sequence

import numpy as np

from ur_cbf_control.self_collision_cbf import evaluate_uaibot_nonadjacent_distances
from ur_cbf_control.self_collision_cbf import SelfCollisionCbfError
from ur_cbf_control.self_collision_cbf import SelfCollisionDistances
from ur_cbf_control.cylinder_obstacle_cbf import (
    CylinderObstacleDistances,
    CylinderObstacleCbfError,
    evaluate_cylinder_obstacle_distances,
)
from ur_cbf_control.box_obstacle_cbf import (
    BoxObstacleDistances,
    BoxObstacleCbfError,
    evaluate_box_obstacle_distances,
)
from ur_cbf_control.uaibot_collision_model import (
    configure_ur3e_rg2_project_collision_model,
)
from ur_cbf_control.uaibot_collision_model import RG2_REFERENCE_WIDTH_M
from ur_cbf_control.uaibot_collision_model import PROJECT_GEOMETRY_SOURCE
from ur_cbf_control.uaibot_collision_model import UaibotCollisionModelError
from ur_cbf_control.uaibot_collision_model import (
    update_ur3e_rg2_gripper_width,
)
from ur_cbf_control.uaibot_collision_model import (
    validate_ur3e_rg2_project_collision_model,
)
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    UAIBOT_DISTANCE_GEOMETRY_SOURCE,
    UaibotCollisionSceneCache,
    UaibotDistanceBackendError,
    UaibotDistanceConfig,
    evaluate_uaibot_box_obstacle_distances,
    evaluate_uaibot_cylinder_obstacle_distances,
    evaluate_uaibot_self_collision_distances,
    resolve_distance_backend,
)


class KinematicsError(RuntimeError):
    """Indica incompatibilidade de modelo ou resultado cinemático inválido."""


@dataclass(frozen=True)
class KinematicModelCorrection:
    """Correcao versionada aplicada ao modelo cinemático de uma dependencia."""

    parameter: str
    upstream_value: float
    corrected_value: float
    reference: str

    def as_record(self) -> dict[str, object]:
        """Retorna uma representacao serializavel para o registro experimental."""

        return {
            "parameter": self.parameter,
            "upstream_value": self.upstream_value,
            "corrected_value": self.corrected_value,
            "reference": self.reference,
        }


@dataclass(frozen=True)
class KinematicState:
    """Estado cartesiano completo na ordem de juntas do modelo.

    O Jacobiano geometrico usa a convencao do UAIbot ``[v; omega]``:
    as tres primeiras linhas sao lineares (m/s) e as tres ultimas angulares
    (rad/s). ``translational_jacobian`` e mantido como campo explicito para
    as CBFs que atuam somente na posicao.
    """

    position: tuple[float, float, float]
    translational_jacobian: np.ndarray
    geometric_jacobian: np.ndarray
    orientation_matrix: np.ndarray


def homogeneous_transform_from_xyz_rpy(
    xyz: Sequence[float],
    rpy: Sequence[float],
) -> np.ndarray:
    """Cria uma HTM usando a convencao URDF Rz(yaw) Ry(pitch) Rx(roll)."""

    translation = np.asarray(xyz, dtype=float).reshape(-1)
    angles = np.asarray(rpy, dtype=float).reshape(-1)
    if translation.size != 3 or not np.all(np.isfinite(translation)):
        raise KinematicsError("eef_offset_xyz deve conter tres valores finitos.")
    if angles.size != 3 or not np.all(np.isfinite(angles)):
        raise KinematicsError("eef_offset_rpy deve conter tres valores finitos.")

    roll, pitch, yaw = angles
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rotation = np.array(
        (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        ),
        dtype=float,
    )
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


_UR3E_OFFICIAL_WRIST_2_D_M = 0.08535
_UR3E_UAIBOT_1_2_7_WRIST_2_D_M = 0.10535
_UR3E_DH_TOLERANCE_M = 1e-10
_UR3E_DH_REFERENCE = (
    "UniversalRobots/Universal_Robots_ROS2_Description@"
    "39242984dc8d1fff9584c922c17c69c58df3591d:"
    "config/ur3e/default_kinematics.yaml"
)


def _correct_ur3e_uaibot_dh(robot: Any) -> tuple[KinematicModelCorrection, ...]:
    """Alinha o d5 do UAIbot 1.2.7 aos parametros oficiais do UR3e.

    O UAIbot 1.2.7 soma 20 mm ao quinto parametro ``d``. Essa diferenca nao e
    uma transformacao fixa de ferramenta: ela altera posicao e Jacobiano de forma
    dependente da configuracao. Por isso a correcao e aplicada no proprio elo DH,
    com validacao estrita do valor conhecido da dependencia.
    """

    links = getattr(robot, "links", None)
    if links is None or len(links) != 6:
        raise KinematicsError(
            "Modelo UAIbot UR3e deve expor exatamente seis elos DH."
        )
    wrist_2_link = links[4]
    try:
        upstream_value = float(wrist_2_link.d)
    except (AttributeError, TypeError, ValueError) as error:
        raise KinematicsError(
            "Quinto elo UAIbot UR3e nao expoe um parametro DH d valido."
        ) from error

    if np.isclose(
        upstream_value,
        _UR3E_OFFICIAL_WRIST_2_D_M,
        rtol=0.0,
        atol=_UR3E_DH_TOLERANCE_M,
    ):
        return ()
    if not np.isclose(
        upstream_value,
        _UR3E_UAIBOT_1_2_7_WRIST_2_D_M,
        rtol=0.0,
        atol=_UR3E_DH_TOLERANCE_M,
    ):
        raise KinematicsError(
            "Parametro DH d5 inesperado no UAIbot UR3e: "
            f"{upstream_value:.12g} m; esperados "
            f"{_UR3E_UAIBOT_1_2_7_WRIST_2_D_M:.5f} m (UAIbot 1.2.7) ou "
            f"{_UR3E_OFFICIAL_WRIST_2_D_M:.5f} m (oficial)."
        )
    if not hasattr(wrist_2_link, "_d"):
        raise KinematicsError(
            "Quinto elo UAIbot UR3e nao permite a correcao versionada de d5."
        )

    wrist_2_link._d = _UR3E_OFFICIAL_WRIST_2_D_M
    corrected_value = float(wrist_2_link.d)
    if not np.isclose(
        corrected_value,
        _UR3E_OFFICIAL_WRIST_2_D_M,
        rtol=0.0,
        atol=_UR3E_DH_TOLERANCE_M,
    ):
        raise KinematicsError("Falha ao aplicar a correcao DH do UR3e no UAIbot.")
    return (
        KinematicModelCorrection(
            parameter="wrist_2_d_m",
            upstream_value=upstream_value,
            corrected_value=corrected_value,
            reference=_UR3E_DH_REFERENCE,
        ),
    )


class UaibotKinematics:
    """Encapsula a API do UAIbot e explicita a ordem das juntas do modelo."""

    def __init__(
        self,
        robot: Any,
        model_joint_names: Sequence[str],
        eef_offset_xyz: Sequence[float],
        eef_offset_rpy: Sequence[float],
        mode: str = "auto",
        model_name: str = "custom",
        model_corrections: Sequence[KinematicModelCorrection] = (),
        requested_mode: str | None = None,
        distance_utils: Any | None = None,
        uaibot_module: Any | None = None,
    ) -> None:
        self.robot = robot
        self.model_joint_names = tuple(str(name) for name in model_joint_names)
        if not self.model_joint_names or len(set(self.model_joint_names)) != len(
            self.model_joint_names
        ):
            raise KinematicsError("Ordem de juntas do modelo vazia ou duplicada.")
        if len(self.model_joint_names) != len(self.robot.links):
            raise KinematicsError(
                "Quantidade de juntas configuradas difere dos elos do modelo UAIbot."
            )
        if mode not in {"auto", "python", "c++"}:
            raise KinematicsError("Modo UAIbot deve ser auto, python ou c++.")
        self.mode = mode
        self.requested_mode = mode if requested_mode is None else requested_mode
        self.model_name = str(model_name)
        self.model_corrections = tuple(model_corrections)
        self.distance_utils = distance_utils
        self.uaibot_module = uaibot_module
        self._distance_cache: UaibotCollisionSceneCache | None = None
        self._self_collision_geometry_validated = False
        self._gripper_width_m: float | None = None
        htm_n_eef = homogeneous_transform_from_xyz_rpy(
            eef_offset_xyz,
            eef_offset_rpy,
        )
        self.robot.set_htm_to_eef(htm_n_eef)

    @classmethod
    def create(
        cls,
        *,
        ur_type: str,
        model_joint_names: Sequence[str],
        eef_offset_xyz: Sequence[float],
        eef_offset_rpy: Sequence[float],
        mode: str = "auto",
    ) -> "UaibotKinematics":
        """Cria o modelo solicitado e rejeita explicitamente modelos sem adaptador."""

        try:
            import uaibot as ub
        except ImportError as error:
            raise KinematicsError("UAIbot nao esta instalado no ambiente.") from error

        factories = {
            "ur3e": ub.Robot.create_ur_ur3e,
        }
        if ur_type not in factories:
            supported = ", ".join(sorted(factories))
            raise KinematicsError(
                f"Modelo {ur_type!r} ainda nao possui adaptador UAIbot; "
                f"suportados: {supported}."
            )
        if mode not in {"auto", "python", "c++"}:
            raise KinematicsError("Modo UAIbot deve ser auto, python ou c++.")
        if mode == "c++":
            raise KinematicsError(
                "Modo UAIbot c++ nao e suportado pelo adaptador UR3e corrigido; "
                "use auto ou python."
            )
        robot = factories[ur_type](
            name=f"{ur_type}_control_model",
            eef_frame_visible=False,
        )
        try:
            configure_ur3e_rg2_project_collision_model(robot, ub)
        except UaibotCollisionModelError as error:
            raise KinematicsError(str(error)) from error
        corrections = _correct_ur3e_uaibot_dh(robot)
        instance = cls(
            robot,
            model_joint_names,
            eef_offset_xyz,
            eef_offset_rpy,
            "python",
            model_name="ur3e_official_ros2_description",
            model_corrections=corrections,
            requested_mode=mode,
            distance_utils=ub.Utils,
            uaibot_module=ub,
        )
        # configure_ur3e_rg2_project_collision_model validou o estado de
        # referência antes de a abertura passar a ser dinâmica.
        instance._self_collision_geometry_validated = True
        instance._gripper_width_m = RG2_REFERENCE_WIDTH_M
        return instance

    def _ensure_distance_cache(self) -> UaibotCollisionSceneCache:
        if self._distance_cache is None:
            try:
                self._distance_cache = UaibotCollisionSceneCache(self.robot)
            except UaibotDistanceBackendError as error:
                raise KinematicsError(str(error)) from error
        return self._distance_cache

    def _ensure_uaibot_module(self) -> Any:
        if self.uaibot_module is None:
            try:
                import uaibot as ub
            except ImportError as error:
                raise KinematicsError(
                    "UAIbot nao esta instalado no ambiente."
                ) from error
            self.uaibot_module = ub
        return self.uaibot_module

    def set_gripper_width(self, width: float) -> None:
        """Sincroniza a geometria interna da RG2 com a abertura comandada."""

        try:
            update_ur3e_rg2_gripper_width(self.robot, width)
            if self._distance_cache is not None:
                self._distance_cache.sync_attached_transforms()
        except (UaibotCollisionModelError, UaibotDistanceBackendError) as error:
            raise KinematicsError(str(error)) from error
        self._gripper_width_m = float(width)

    def evaluate(self, model_positions: Sequence[float]) -> KinematicState:
        """Calcula pose e Jacobiano geometrico para uma configuração."""

        positions = np.asarray(model_positions, dtype=float).reshape(-1)
        if positions.size != len(self.model_joint_names):
            raise KinematicsError(
                "Dimensao da configuracao difere da ordem de juntas do modelo."
            )
        if not np.all(np.isfinite(positions)):
            raise KinematicsError("Configuracao contém NaN ou infinito.")
        try:
            jacobian, htm_eef = self.robot.jac_geo(
                q=positions,
                axis="eef",
                mode=self.mode,
            )
        except Exception as error:
            raise KinematicsError(f"Falha na cinemática UAIbot: {error}") from error

        jacobian_array = np.asarray(jacobian, dtype=float)
        htm_array = np.asarray(htm_eef, dtype=float)
        expected_shape = (6, len(self.model_joint_names))
        if jacobian_array.shape != expected_shape:
            raise KinematicsError(
                f"Jacobiano UAIbot tem forma {jacobian_array.shape}; "
                f"esperada {expected_shape}."
            )
        if htm_array.shape != (4, 4):
            raise KinematicsError("Transformacao do efetuador nao e 4x4.")
        values = np.concatenate((jacobian_array.reshape(-1), htm_array.reshape(-1)))
        if not np.all(np.isfinite(values)):
            raise KinematicsError("Cinematica UAIbot contem NaN ou infinito.")
        position = tuple(float(value) for value in htm_array[:3, 3])
        return KinematicState(
            position=position,
            translational_jacobian=jacobian_array[:3, :].copy(),
            geometric_jacobian=jacobian_array.copy(),
            orientation_matrix=htm_array[:3, :3].copy(),
        )

    def evaluate_self_collision(
        self,
        model_positions: Sequence[float],
        *,
        tolerance: float = 5e-4,
        max_iterations: int = 20,
        excluded_pair_labels: Sequence[str] = (),
        distance_mode: str = "python",
        h: float = 0.0,
        eps: float = 0.0,
    ) -> SelfCollisionDistances:
        """Avalia todos os pares nao adjacentes do modelo interno UAIbot.

        Todos os pares separados por pelo menos um elo intermediario sao
        preservados entre ciclos. Por padrao usa o modo Python legado; quando
        ``distance_mode`` e ``auto`` ou ``c++`` (ou ``h>0``/``eps>0``), utiliza
        o cache compartilhado ``UaibotCollisionSceneCache`` com warm-start.
        """

        positions = np.asarray(model_positions, dtype=float).reshape(-1)
        if positions.size != len(self.model_joint_names):
            raise KinematicsError(
                "Dimensao da configuracao difere da ordem de juntas do modelo."
            )
        if not np.all(np.isfinite(positions)):
            raise KinematicsError("Configuracao contém NaN ou infinito.")
        if not math.isfinite(tolerance) or tolerance <= 0.0:
            raise KinematicsError(
                "Tolerancia de distancia deve ser finita e positiva."
            )
        if max_iterations <= 0:
            raise KinematicsError(
                "Numero maximo de iteracoes de distancia deve ser positivo."
            )
        if self.distance_utils is None:
            raise KinematicsError(
                "Backend UAIbot Utils.compute_dist nao foi configurado."
            )

        if not self._self_collision_geometry_validated:
            try:
                validate_ur3e_rg2_project_collision_model(self.robot)
            except UaibotCollisionModelError as error:
                raise KinematicsError(str(error)) from error
            self._self_collision_geometry_validated = True

        normalized_mode = str(distance_mode).strip().lower()
        use_shared_backend = (
            normalized_mode != "python" or float(h) > 0.0 or float(eps) > 0.0
        )
        try:
            if use_shared_backend:
                config = UaibotDistanceConfig(
                    mode=normalized_mode,
                    h=float(h),
                    eps=float(eps),
                    tolerance=float(tolerance),
                    max_iterations=int(max_iterations),
                )
                return evaluate_uaibot_self_collision_distances(
                    self._ensure_distance_cache(),
                    positions,
                    distance_utils=self.distance_utils,
                    config=config,
                    geometry_source=PROJECT_GEOMETRY_SOURCE,
                    excluded_pair_labels=excluded_pair_labels,
                )
            return evaluate_uaibot_nonadjacent_distances(
                self.robot,
                positions,
                distance_utils=self.distance_utils,
                tolerance=float(tolerance),
                max_iterations=int(max_iterations),
                geometry_source=PROJECT_GEOMETRY_SOURCE,
                excluded_pair_labels=excluded_pair_labels,
            )
        except (SelfCollisionCbfError, UaibotDistanceBackendError) as error:
            raise KinematicsError(str(error)) from error
        except Exception as error:
            raise KinematicsError(
                f"Falha ao calcular distancias de autocolisao UAIbot: {error}"
            ) from error

    def evaluate_cylinder_obstacle(
        self,
        model_positions: Sequence[float],
        *,
        center_xy: Sequence[float],
        radius: float,
        height: float,
        backend: str = DEFAULT_DISTANCE_BACKEND,
        uaibot_config: UaibotDistanceConfig | None = None,
        cache_key: str = "cylinder",
    ) -> CylinderObstacleDistances:
        """Avalia a distância dos volumes do robô a um cilindro estático."""

        positions = np.asarray(model_positions, dtype=float).reshape(-1)
        if positions.size != len(self.model_joint_names):
            raise KinematicsError(
                "Dimensão da configuração difere da ordem do modelo."
            )
        try:
            selected_backend = resolve_distance_backend(backend)
            if selected_backend == "uaibot":
                return evaluate_uaibot_cylinder_obstacle_distances(
                    self._ensure_distance_cache(),
                    positions,
                    center_xy=center_xy,
                    radius=radius,
                    height=height,
                    uaibot_module=self._ensure_uaibot_module(),
                    config=uaibot_config,
                    geometry_source=UAIBOT_DISTANCE_GEOMETRY_SOURCE,
                    cache_key=cache_key,
                )
            return evaluate_cylinder_obstacle_distances(
                self.robot,
                positions,
                center_xy=center_xy,
                radius=radius,
                height=height,
                geometry_source=(
                    "ur-task-space-cbf-ros2@0.6.44:"
                    "ur_cbf_control/cylinder_obstacle_cbf.py"
                ),
            )
        except (CylinderObstacleCbfError, UaibotDistanceBackendError) as error:
            raise KinematicsError(
                f"Falha ao calcular distância ao obstáculo cilíndrico: {error}"
            ) from error

    def evaluate_box_obstacle(
        self,
        model_positions: Sequence[float],
        *,
        center: Sequence[float],
        size: Sequence[float],
        excluded_pair_labels: Sequence[str] = (),
        backend: str = DEFAULT_DISTANCE_BACKEND,
        uaibot_config: UaibotDistanceConfig | None = None,
        orientation: Sequence[float] | Sequence[Sequence[float]] | None = None,
        cache_key: str = "cube",
    ) -> BoxObstacleDistances:
        """Avalia a distancia dos volumes do robo a uma caixa fixa na cena."""

        positions = np.asarray(model_positions, dtype=float).reshape(-1)
        if positions.size != len(self.model_joint_names):
            raise KinematicsError(
                "Dimensao da configuracao difere da ordem do modelo."
            )
        try:
            selected_backend = resolve_distance_backend(backend)
            if selected_backend == "uaibot":
                return evaluate_uaibot_box_obstacle_distances(
                    self._ensure_distance_cache(),
                    positions,
                    center=center,
                    size=size,
                    uaibot_module=self._ensure_uaibot_module(),
                    config=uaibot_config,
                    orientation=orientation,
                    excluded_pair_labels=excluded_pair_labels,
                    geometry_source=UAIBOT_DISTANCE_GEOMETRY_SOURCE,
                    cache_key=cache_key,
                )
            return evaluate_box_obstacle_distances(
                self.robot,
                positions,
                center=center,
                size=size,
                geometry_source=(
                    "ur-task-space-cbf-ros2@0.6.44:"
                    "ur_cbf_control/box_obstacle_cbf.py"
                ),
                excluded_pair_labels=excluded_pair_labels,
            )
        except (BoxObstacleCbfError, UaibotDistanceBackendError) as error:
            raise KinematicsError(
                f"Falha ao calcular distancia ao obstaculo em caixa: {error}"
            ) from error
