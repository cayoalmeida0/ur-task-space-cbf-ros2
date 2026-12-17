"""Launcher generico que executa um cenario da matriz de robustez por indice ou ID."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from ur_cbf_control.scenario_matrix import select_scenario
from ur_cbf_control.task_frames import SUPPORTED_ONROBOT_TYPES
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    DEFAULT_UAIBOT_DISTANCE_MODE,
    resolve_distance_backend,
)


def launch_setup(context):
    selector = LaunchConfiguration("scenario").perform(context)
    scenario = select_scenario(selector)
    distance_backend = LaunchConfiguration("distance_backend").perform(context)
    resolve_distance_backend(
        distance_backend,
        LaunchConfiguration("cylinder_distance_backend").perform(context),
    )
    resolve_distance_backend(
        distance_backend,
        LaunchConfiguration("cube_distance_backend").perform(context),
    )
    resolve_distance_backend(
        distance_backend,
        LaunchConfiguration("drop_box_distance_backend").perform(context),
    )

    overrides = {
        "execute_test": LaunchConfiguration("execute_test").perform(context),
        "ur_type": LaunchConfiguration("ur_type").perform(context),
        "onrobot_type": LaunchConfiguration("onrobot_type").perform(context),
        "result_directory": LaunchConfiguration("result_directory").perform(context),
        "challenging_position_gains": LaunchConfiguration(
            "challenging_position_gains"
        ).perform(context),
        "challenging_orientation_gains": LaunchConfiguration(
            "challenging_orientation_gains"
        ).perform(context),
        "couple_orientation_gains_to_position": LaunchConfiguration(
            "couple_orientation_gains_to_position"
        ).perform(context),
        "max_angular_speed": LaunchConfiguration("max_angular_speed").perform(
            context
        ),
        "orientation_error_mode": LaunchConfiguration(
            "orientation_error_mode"
        ).perform(context),
        "grasp_yaw_symmetry_pi": LaunchConfiguration(
            "grasp_yaw_symmetry_pi"
        ).perform(context),
        "manipulation_home_orientation_mode": LaunchConfiguration(
            "manipulation_home_orientation_mode"
        ).perform(context),
        "intermediate_waypoint_tolerance": LaunchConfiguration(
            "intermediate_waypoint_tolerance"
        ).perform(context),
        "intermediate_hold_duration": LaunchConfiguration(
            "intermediate_hold_duration"
        ).perform(context),
        "success_hold_duration": LaunchConfiguration(
            "success_hold_duration"
        ).perform(context),
        "settle_duration": LaunchConfiguration("settle_duration").perform(context),
        "require_cube_verification": LaunchConfiguration(
            "require_cube_verification"
        ).perform(context),
        "distance_backend": LaunchConfiguration("distance_backend").perform(
            context
        ),
        "cylinder_distance_backend": LaunchConfiguration(
            "cylinder_distance_backend"
        ).perform(context),
        "cube_distance_backend": LaunchConfiguration(
            "cube_distance_backend"
        ).perform(context),
        "drop_box_distance_backend": LaunchConfiguration(
            "drop_box_distance_backend"
        ).perform(context),
        "self_collision_distance_mode": LaunchConfiguration(
            "self_collision_distance_mode"
        ).perform(context),
        "uaibot_distance_mode": LaunchConfiguration(
            "uaibot_distance_mode"
        ).perform(context),
        "uaibot_distance_h": LaunchConfiguration("uaibot_distance_h").perform(
            context
        ),
        "uaibot_distance_eps": LaunchConfiguration(
            "uaibot_distance_eps"
        ).perform(context),
        "uaibot_distance_tolerance": LaunchConfiguration(
            "uaibot_distance_tolerance"
        ).perform(context),
        "uaibot_distance_max_iterations": LaunchConfiguration(
            "uaibot_distance_max_iterations"
        ).perform(context),
    }
    experiment_id_override = (
        LaunchConfiguration("experiment_id").perform(context).strip()
    )
    if experiment_id_override:
        overrides["experiment_id"] = experiment_id_override

    arguments = scenario.to_control_launch_arguments(extra_arguments=overrides)
    controller = PathJoinSubstitution(
        [FindPackageShare("ur_cbf_control"), "launch", "cartesian_position.launch.py"]
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(controller),
            launch_arguments=arguments.items(),
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value="0",
                description=(
                    "Indice (0-based) ou scenario_id da matriz de robustez "
                    "(use 'python3 -m ur_cbf_control.scenario_matrix --list')."
                ),
            ),
            DeclareLaunchArgument(
                "execute_test",
                default_value="true",
                choices=["true", "false"],
                description="Armamento explicito do ensaio de manipulacao.",
            ),
            DeclareLaunchArgument(
                "ur_type",
                default_value="ur3e",
                description="Modelo Universal Robots ativo na simulacao.",
            ),
            DeclareLaunchArgument(
                "onrobot_type",
                default_value=EnvironmentVariable(
                    "ONROBOT_TYPE",
                    default_value="rg2",
                ),
                choices=SUPPORTED_ONROBOT_TYPES,
                description="Gripper que define o frame cartesiano controlado.",
            ),
            DeclareLaunchArgument(
                "experiment_id",
                default_value="",
                description=(
                    "Sobrescreve o experiment_id gerado pelo cenario quando nao vazio."
                ),
            ),
            DeclareLaunchArgument(
                "result_directory",
                default_value="/workspace/results",
                description="Diretorio dos arquivos JSON experimentais.",
            ),
            DeclareLaunchArgument(
                "challenging_position_gains",
                default_value="[0.0, 0.0, 0.0]",
                description=(
                    "Opt-in: ganhos de posicao [kx, ky, kz] para perfil "
                    "challenging/manipulacao; [0, 0, 0] preserva position_gains."
                ),
            ),
            DeclareLaunchArgument(
                "challenging_orientation_gains",
                default_value="[0.0, 0.0, 0.0]",
                description=(
                    "Opt-in: ganhos angulares [krx, kry, krz] para perfil "
                    "challenging/manipulacao; [0, 0, 0] preserva orientation_gains."
                ),
            ),
            DeclareLaunchArgument(
                "couple_orientation_gains_to_position",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Opt-in: escala orientation_gains proporcionalmente quando "
                    "challenging_position_gains estiver ativo."
                ),
            ),
            DeclareLaunchArgument(
                "max_angular_speed",
                default_value="0.0",
                description=(
                    "Opt-in: limite angular separado (rad/s) na saturacao [v; omega]; "
                    "0.0 preserva saturacao combinada."
                ),
            ),
            DeclareLaunchArgument(
                "orientation_error_mode",
                default_value="vee",
                choices=["vee", "log"],
                description=(
                    "Opt-in: metrica de erro angular (vee preserva o padrao; "
                    "log usa mapa logaritmico em SO(3) sem singularidade a 180 deg)."
                ),
            ),
            DeclareLaunchArgument(
                "grasp_yaw_symmetry_pi",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Opt-in: escolhe entre yaw e yaw+pi a orientacao vertical "
                    "mais proxima da pose inicial (garras paralelas simetricas)."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_home_orientation_mode",
                default_value="target",
                choices=["target", "initial", "position_only"],
                description=(
                    "Opt-in: orientacao no waypoint HOME (target preserva o padrao; "
                    "initial recupera orientacao inicial; position_only regula so posicao)."
                ),
            ),
            DeclareLaunchArgument(
                "intermediate_waypoint_tolerance",
                default_value="0.0",
                description=(
                    "Opt-in: tolerancia de transicao (m) para waypoints "
                    "intermediarios; 0.0 preserva position_tolerance."
                ),
            ),
            DeclareLaunchArgument(
                "intermediate_hold_duration",
                default_value="-1.0",
                description=(
                    "Opt-in: hold (s) para waypoints intermediarios; "
                    "-1.0 preserva success_hold_duration."
                ),
            ),
            DeclareLaunchArgument(
                "success_hold_duration",
                default_value="0.5",
                description="Hold de validacao de parada (s) no alvo final.",
            ),
            DeclareLaunchArgument(
                "settle_duration",
                default_value="0.5",
                description="Tempo de estabilizacao inicial (s).",
            ),
            DeclareLaunchArgument(
                "require_cube_verification",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Opt-in: reprova o ensaio se a verificacao fisica do cubo falhar."
                ),
            ),
            DeclareLaunchArgument(
                "distance_backend",
                default_value=DEFAULT_DISTANCE_BACKEND,
                description=(
                    "Backend de distancia das CBFs (exclusivamente 'uaibot'; "
                    "'analytic' foi removido)."
                ),
            ),
            DeclareLaunchArgument(
                "cylinder_distance_backend",
                default_value="",
                description="Sobrescrita opcional do backend da mesa ('' ou 'uaibot').",
            ),
            DeclareLaunchArgument(
                "cube_distance_backend",
                default_value="",
                description="Sobrescrita opcional do backend do cubo ('' ou 'uaibot').",
            ),
            DeclareLaunchArgument(
                "drop_box_distance_backend",
                default_value="",
                description="Sobrescrita opcional do backend da caixa ('' ou 'uaibot').",
            ),
            DeclareLaunchArgument(
                "self_collision_distance_mode",
                default_value=DEFAULT_UAIBOT_DISTANCE_MODE,
                choices=["auto", "c++", "python"],
                description="Modo da autocolisao UAIbot no cache compartilhado.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_mode",
                default_value="auto",
                choices=["auto", "c++", "python"],
                description="Modo de Utils.compute_dist no backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_h",
                default_value="0.001",
                description="Parametro GAP h (m) no backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_eps",
                default_value="0.0005",
                description="Parametro GAP eps (m) no backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_tolerance",
                default_value="0.0005",
                description="Tolerancia (m) do backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_max_iterations",
                default_value="20",
                description="Maximo de iteracoes no backend UAIbot.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
