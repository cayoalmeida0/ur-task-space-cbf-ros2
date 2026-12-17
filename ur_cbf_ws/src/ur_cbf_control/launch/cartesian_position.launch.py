from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import EnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from ur_cbf_control.task_frames import SUPPORTED_ONROBOT_TYPES
from ur_cbf_control.task_frames import get_task_frame_spec
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    DEFAULT_UAIBOT_DISTANCE_MODE,
    resolve_distance_backend,
)


def launch_setup(context):
    onrobot_type = LaunchConfiguration("onrobot_type").perform(context)
    get_task_frame_spec(onrobot_type)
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
    config_file = PathJoinSubstitution(
        [FindPackageShare("ur_cbf_control"), "config", "cartesian_position.yaml"]
    )

    return [
        Node(
            package="ur_cbf_control",
            executable="cartesian_position_test",
            name="cartesian_position_test",
            output="screen",
            parameters=[
                config_file,
                {
                    "execute_test": ParameterValue(
                        LaunchConfiguration("execute_test"),
                        value_type=bool,
                    ),
                    "ur_type": LaunchConfiguration("ur_type"),
                    "onrobot_type": onrobot_type,
                    "task_type": LaunchConfiguration("task_type"),
                    "controller_mode": LaunchConfiguration("controller_mode"),
                    "task_control_mode": LaunchConfiguration("task_control_mode"),
                    "orientation_target_mode": LaunchConfiguration(
                        "orientation_target_mode"
                    ),
                    "manipulation_grasp_yaw": ParameterValue(
                        LaunchConfiguration("manipulation_grasp_yaw"),
                        value_type=float,
                    ),
                    "manipulation_object_frame": LaunchConfiguration(
                        "manipulation_object_frame"
                    ),
                    "cube_pose_topic": LaunchConfiguration("cube_pose_topic"),
                    "cube_pose_timeout": ParameterValue(
                        LaunchConfiguration("cube_pose_timeout"),
                        value_type=float,
                    ),
                    # Sem value_type explicito, o launch_ros interpreta as
                    # listas YAML como arrays de parametros ROS.
                    "cube_position": LaunchConfiguration("cube_position"),
                    "drop_position": LaunchConfiguration("drop_position"),
                    "manipulation_home_mode": LaunchConfiguration(
                        "manipulation_home_mode"
                    ),
                    "manipulation_home_position": LaunchConfiguration(
                        "manipulation_home_position"
                    ),
                    "manipulation_home_height": ParameterValue(
                        LaunchConfiguration("manipulation_home_height"),
                        value_type=float,
                    ),
                    "manipulation_home_orientation_mode": LaunchConfiguration(
                        "manipulation_home_orientation_mode"
                    ),
                    "cylinder_position": LaunchConfiguration(
                        "cylinder_position"
                    ),
                    "cylinder_radius": ParameterValue(
                        LaunchConfiguration("cylinder_radius"), value_type=float
                    ),
                    "cylinder_height": ParameterValue(
                        LaunchConfiguration("cylinder_height"), value_type=float
                    ),
                    "drop_box_size": LaunchConfiguration("drop_box_size"),
                    "drop_box_center_z": ParameterValue(
                        LaunchConfiguration("drop_box_center_z"),
                        value_type=float,
                    ),
                    "drop_box_safe_distance": ParameterValue(
                        LaunchConfiguration("drop_box_safe_distance"),
                        value_type=float,
                    ),
                    "manipulation_approach_height": ParameterValue(
                        LaunchConfiguration("manipulation_approach_height"),
                        value_type=float,
                    ),
                    "manipulation_lift_height": ParameterValue(
                        LaunchConfiguration("manipulation_lift_height"),
                        value_type=float,
                    ),
                    "trajectory_profile": LaunchConfiguration(
                        "trajectory_profile"
                    ),
                    "position_gains": LaunchConfiguration("position_gains"),
                    "challenging_position_gains": LaunchConfiguration(
                        "challenging_position_gains"
                    ),
                    "challenging_orientation_gains": LaunchConfiguration(
                        "challenging_orientation_gains"
                    ),
                    "couple_orientation_gains_to_position": ParameterValue(
                        LaunchConfiguration(
                            "couple_orientation_gains_to_position"
                        ),
                        value_type=bool,
                    ),
                    "max_angular_speed": ParameterValue(
                        LaunchConfiguration("max_angular_speed"),
                        value_type=float,
                    ),
                    "orientation_error_mode": LaunchConfiguration(
                        "orientation_error_mode"
                    ),
                    "grasp_yaw_symmetry_pi": ParameterValue(
                        LaunchConfiguration("grasp_yaw_symmetry_pi"),
                        value_type=bool,
                    ),
                    "position_tolerance": ParameterValue(
                        LaunchConfiguration("position_tolerance"),
                        value_type=float,
                    ),
                    "intermediate_waypoint_tolerance": ParameterValue(
                        LaunchConfiguration("intermediate_waypoint_tolerance"),
                        value_type=float,
                    ),
                    "settle_duration": ParameterValue(
                        LaunchConfiguration("settle_duration"),
                        value_type=float,
                    ),
                    "success_hold_duration": ParameterValue(
                        LaunchConfiguration("success_hold_duration"),
                        value_type=float,
                    ),
                    "intermediate_hold_duration": ParameterValue(
                        LaunchConfiguration("intermediate_hold_duration"),
                        value_type=float,
                    ),
                    "self_collision_cbf_mode": LaunchConfiguration(
                        "self_collision_cbf_mode"
                    ),
                    "self_collision_witness_mode": LaunchConfiguration(
                        "self_collision_witness_mode"
                    ),
                    "workspace_cbf_mode": LaunchConfiguration(
                        "workspace_cbf_mode"
                    ),
                    "workspace_boundary_witness_topic": LaunchConfiguration(
                        "workspace_boundary_witness_topic"
                    ),
                    "cylinder_cbf_mode": LaunchConfiguration(
                        "cylinder_cbf_mode"
                    ),
                    "cylinder_safe_distance": ParameterValue(
                        LaunchConfiguration("cylinder_safe_distance"),
                        value_type=float,
                    ),
                    "cylinder_cbf_gain": ParameterValue(
                        LaunchConfiguration("cylinder_cbf_gain"),
                        value_type=float,
                    ),
                    "cylinder_witness_mode": LaunchConfiguration(
                        "cylinder_witness_mode"
                    ),
                    "cylinder_obstacle_topic": LaunchConfiguration(
                        "cylinder_obstacle_topic"
                    ),
                    "cylinder_obstacle_frame": LaunchConfiguration(
                        "cylinder_obstacle_frame"
                    ),
                    "cube_size": ParameterValue(
                        LaunchConfiguration("cube_size"), value_type=float
                    ),
                    "cube_cbf_mode": LaunchConfiguration("cube_cbf_mode"),
                    "cube_safe_distance": ParameterValue(
                        LaunchConfiguration("cube_safe_distance"),
                        value_type=float,
                    ),
                    "cube_cbf_gain": ParameterValue(
                        LaunchConfiguration("cube_cbf_gain"),
                        value_type=float,
                    ),
                    "cube_cbf_contact_activation_distance": ParameterValue(
                        LaunchConfiguration(
                            "cube_cbf_contact_activation_distance"
                        ),
                        value_type=float,
                    ),
                    "cube_cbf_excluded_pairs": LaunchConfiguration(
                        "cube_cbf_excluded_pairs"
                    ),
                    "cube_witness_mode": LaunchConfiguration(
                        "cube_witness_mode"
                    ),
                    "cube_witness_topic": LaunchConfiguration(
                        "cube_witness_topic"
                    ),
                    "cube_obstacle_topic": LaunchConfiguration(
                        "cube_obstacle_topic"
                    ),
                    "cube_obstacle_frame": LaunchConfiguration(
                        "cube_obstacle_frame"
                    ),
                    "drop_box_obstacle_topic": LaunchConfiguration(
                        "drop_box_obstacle_topic"
                    ),
                    "drop_box_obstacle_frame": LaunchConfiguration(
                        "drop_box_obstacle_frame"
                    ),
                    "drop_box_witness_mode": LaunchConfiguration(
                        "drop_box_witness_mode"
                    ),
                    "drop_box_witness_topic": LaunchConfiguration(
                        "drop_box_witness_topic"
                    ),
                    "distance_backend": LaunchConfiguration("distance_backend"),
                    "cylinder_distance_backend": LaunchConfiguration(
                        "cylinder_distance_backend"
                    ),
                    "cube_distance_backend": LaunchConfiguration(
                        "cube_distance_backend"
                    ),
                    "drop_box_distance_backend": LaunchConfiguration(
                        "drop_box_distance_backend"
                    ),
                    "self_collision_distance_mode": LaunchConfiguration(
                        "self_collision_distance_mode"
                    ),
                    "uaibot_distance_mode": LaunchConfiguration(
                        "uaibot_distance_mode"
                    ),
                    "uaibot_distance_h": ParameterValue(
                        LaunchConfiguration("uaibot_distance_h"),
                        value_type=float,
                    ),
                    "uaibot_distance_eps": ParameterValue(
                        LaunchConfiguration("uaibot_distance_eps"),
                        value_type=float,
                    ),
                    "uaibot_distance_tolerance": ParameterValue(
                        LaunchConfiguration("uaibot_distance_tolerance"),
                        value_type=float,
                    ),
                    "uaibot_distance_max_iterations": ParameterValue(
                        LaunchConfiguration("uaibot_distance_max_iterations"),
                        value_type=int,
                    ),
                    "require_cube_verification": ParameterValue(
                        LaunchConfiguration("require_cube_verification"),
                        value_type=bool,
                    ),
                    "max_control_duration": ParameterValue(
                        LaunchConfiguration("max_control_duration"),
                        value_type=float,
                    ),
                    "max_wall_control_duration": ParameterValue(
                        LaunchConfiguration("max_wall_control_duration"),
                        value_type=float,
                    ),
                    "experiment_id": LaunchConfiguration("experiment_id"),
                    "result_directory": LaunchConfiguration("result_directory"),
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "execute_test",
                default_value="false",
                choices=["true", "false"],
                description="Armamento explicito da regulacao cartesiana.",
            ),
            DeclareLaunchArgument(
                "ur_type",
                default_value="ur3e",
                description="Modelo que deve coincidir com a simulacao ativa.",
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
                "trajectory_profile",
                default_value="simple",
                choices=["simple", "complex", "challenging"],
                description="Seleciona regulacao simples ou trajetoria multi-waypoint.",
            ),
            DeclareLaunchArgument(
                "position_gains",
                default_value="[1.0, 1.0, 1.0]",
                description="Ganhos proporcionais de posicao [kx, ky, kz].",
            ),
            DeclareLaunchArgument(
                "challenging_position_gains",
                default_value="[0.0, 0.0, 0.0]",
                description=(
                    "Opt-in: ganhos de posicao [kx, ky, kz] para perfil "
                    "challenging/manipulacao; [0.0, 0.0, 0.0] herda position_gains."
                ),
            ),
            DeclareLaunchArgument(
                "challenging_orientation_gains",
                default_value="[0.0, 0.0, 0.0]",
                description=(
                    "Opt-in: ganhos angulares [krx, kry, krz] para perfil "
                    "challenging/manipulacao; [0.0, 0.0, 0.0] herda orientation_gains."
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
                "position_tolerance",
                default_value="0.001",
                description="Tolerancia de convergencia no alvo final (m).",
            ),
            DeclareLaunchArgument(
                "intermediate_waypoint_tolerance",
                default_value="0.0",
                description=(
                    "Opt-in: tolerancia de transicao (m) para waypoints "
                    "intermediarios; 0.0 herda position_tolerance."
                ),
            ),
            DeclareLaunchArgument(
                "settle_duration",
                default_value="0.5",
                description="Tempo de estabilizacao inicial (s).",
            ),
            DeclareLaunchArgument(
                "success_hold_duration",
                default_value="0.5",
                description="Tempo de hold para validacao de parada no alvo final (s).",
            ),
            DeclareLaunchArgument(
                "intermediate_hold_duration",
                default_value="-1.0",
                description=(
                    "Opt-in: tempo de hold (s) para waypoints intermediarios "
                    "(>= 0.0); -1.0 herda success_hold_duration."
                ),
            ),
            DeclareLaunchArgument(
                "task_type",
                default_value="cartesian",
                choices=["cartesian", "manipulation"],
                description="Ensaio cartesiano simples ou pick-and-place fisico.",
            ),
            DeclareLaunchArgument(
                "controller_mode",
                default_value="qp",
                choices=["dls", "qp"],
                description="Resolvedor nominal usado no ensaio comparativo.",
            ),
            DeclareLaunchArgument(
                "task_control_mode",
                default_value="pose",
                choices=["position", "position_vertical", "pose"],
                description=(
                    "position usa Jv; position_vertical controla posição e inclinação "
                    "mantendo yaw livre; pose usa [v; omega]."
                ),
            ),
            DeclareLaunchArgument(
                "orientation_target_mode",
                default_value="initial",
                choices=["initial", "vertical", "vertical_yaw", "rpy"],
                description=(
                    "Alvo angular inicial, vertical, vertical com yaw fixo "
                    "ou RPY configurado."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_grasp_yaw",
                default_value="0.0",
                description=(
                    "Yaw da pose de pega em radianos; 0 e pi/2 alinham as "
                    "faces do cubo axis-aligned."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_object_frame",
                default_value="base_link",
                choices=["base_link", "base"],
                description=(
                    "Frame das posicoes do cubo e da caixa na cena de manipulacao."
                ),
            ),
            DeclareLaunchArgument(
                "cube_pose_topic",
                default_value="/model/manipulation_cube/pose",
                description="Pose Gazebo do cubo dinamico usada no RViz e na CBF.",
            ),
            DeclareLaunchArgument(
                "cube_pose_timeout",
                default_value="0.25",
                description="Tempo de validade da ultima pose recebida do cubo.",
            ),
            DeclareLaunchArgument(
                "cube_position",
                default_value="[-0.35, 0.0, 0.17]",
                description=(
                    "Posicao do centro do cubo no frame manipulation_object_frame."
                ),
            ),
            DeclareLaunchArgument(
                "drop_position",
                default_value="[-0.30, 0.18]",
                description=(
                    "Posicao x,y da caixa no frame manipulation_object_frame."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_home_mode",
                default_value="initial",
                choices=["initial", "fixed"],
                description=(
                    "HOME da manipulacao: pose inicial capturada ou posicao fixa em base."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_home_position",
                default_value="[0.0, 0.0, 0.30]",
                description=(
                    "Posicao HOME fixa em base quando manipulation_home_mode:=fixed."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_home_height",
                default_value="0.30",
                description=(
                    "Altura maxima do HOME inicial; x/y permanecem na pose capturada."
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
                "cylinder_position",
                default_value="[-0.35, 0.0]",
                description="Centro x,y do cilindro no frame da cena.",
            ),
            DeclareLaunchArgument(
                "cylinder_radius",
                default_value="0.08",
                description="Raio do cilindro usado pela CBF externa.",
            ),
            DeclareLaunchArgument(
                "cylinder_height",
                default_value="0.15",
                description="Altura do cilindro usada pela CBF externa.",
            ),
            DeclareLaunchArgument(
                "drop_box_size",
                default_value="[0.08, 0.08, 0.04]",
                description="Dimensoes [x,y,z] da caixa mostrada no RViz.",
            ),
            DeclareLaunchArgument(
                "drop_box_center_z",
                default_value="0.02",
                description="Altura do centro da caixa no frame base.",
            ),
            DeclareLaunchArgument(
                "drop_box_safe_distance",
                default_value="0.005",
                description="Margem visual adicional da caixa no RViz.",
            ),
            DeclareLaunchArgument(
                "manipulation_approach_height",
                default_value="0.05",
                description=(
                    "Legado: mantido por compatibilidade, nao cria waypoint."
                ),
            ),
            DeclareLaunchArgument(
                "manipulation_lift_height",
                default_value="0.05",
                description=(
                    "Legado: mantido por compatibilidade, nao cria waypoint."
                ),
            ),
            DeclareLaunchArgument(
                "self_collision_cbf_mode",
                default_value="off",
                choices=["off", "monitor", "enforce"],
                description=(
                    "Desliga, monitora ou impoe a CBF de autocolisao no QP."
                ),
            ),
            DeclareLaunchArgument(
                "self_collision_witness_mode",
                default_value="closest",
                choices=["off", "closest", "all"],
                description="Seleciona os pares exibidos como witness points.",
            ),
            DeclareLaunchArgument(
                "workspace_cbf_mode",
                default_value="monitor",
                choices=["off", "monitor", "enforce"],
                description=(
                    "Desliga, monitora ou impoe a CBF do envelope cartesiano."
                ),
            ),
            DeclareLaunchArgument(
                "workspace_boundary_witness_topic",
                default_value="/workspace/boundary_witness_markers",
                description="Topico do witness do plano de workspace mais proximo.",
            ),
            DeclareLaunchArgument(
                "cylinder_cbf_mode",
                default_value="off",
                choices=["off", "monitor", "enforce"],
                description="CBF para o cilindro da cena.",
            ),
            DeclareLaunchArgument(
                "cylinder_safe_distance",
                default_value="0.03",
                description="Margem geométrica para o cilindro.",
            ),
            DeclareLaunchArgument(
                "cylinder_cbf_gain",
                default_value="5.0",
                description="Ganho da CBF do cilindro.",
            ),
            DeclareLaunchArgument(
                "cylinder_witness_mode",
                default_value="closest",
                choices=["off", "closest", "all"],
                description="Witness points do cilindro.",
            ),
            DeclareLaunchArgument(
                "cylinder_obstacle_topic",
                default_value="/table_collision/obstacle_marker",
                description="Topico do volume da mesa no RViz.",
            ),
            DeclareLaunchArgument(
                "cylinder_obstacle_frame",
                default_value="base",
                description="Frame do volume da mesa no RViz.",
            ),
            DeclareLaunchArgument(
                "cube_size",
                default_value="0.04",
                description="Aresta do cubo usada pela CBF externa.",
            ),
            DeclareLaunchArgument(
                "cube_cbf_mode",
                default_value="off",
                choices=["off", "monitor", "enforce"],
                description="CBF para o cubo da cena.",
            ),
            DeclareLaunchArgument(
                "cube_safe_distance",
                default_value="0.005",
                description="Margem geometrica adicional para o cubo.",
            ),
            DeclareLaunchArgument(
                "cube_cbf_gain",
                default_value="5.0",
                description="Ganho da CBF do cubo.",
            ),
            DeclareLaunchArgument(
                "cube_cbf_contact_activation_distance",
                default_value="0.06",
                description=(
                    "Distancia do TCP ao alvo na qual o contato final das pontas "
                    "pode ser liberado. Antes disso todos os volumes sao protegidos."
                ),
            ),
            DeclareLaunchArgument(
                "cube_cbf_excluded_pairs",
                default_value=(
                    "['link_5_obj_4', 'link_5_obj_5', "
                    "'link_5_obj_6', 'link_5_obj_7']"
                ),
                description=(
                    "Volumes móveis da RG2 permitidos no contato final com o cubo."
                ),
            ),
            DeclareLaunchArgument(
                "cube_witness_mode",
                default_value="closest",
                choices=["off", "closest", "all"],
                description="Witness points do cubo.",
            ),
            DeclareLaunchArgument(
                "cube_witness_topic",
                default_value="/cube_collision/witness_markers",
                description="Topico dos witness points do cubo.",
            ),
            DeclareLaunchArgument(
                "cube_obstacle_topic",
                default_value="/cube_collision/obstacle_marker",
                description="Topico do volume do cubo no RViz.",
            ),
            DeclareLaunchArgument(
                "cube_obstacle_frame",
                default_value="base",
                description="Frame do volume do cubo no RViz.",
            ),
            DeclareLaunchArgument(
                "drop_box_obstacle_topic",
                default_value="/drop_box/obstacle_marker",
                description="Topico do volume da caixa no RViz.",
            ),
            DeclareLaunchArgument(
                "drop_box_obstacle_frame",
                default_value="base",
                description="Frame do volume da caixa no RViz.",
            ),
            DeclareLaunchArgument(
                "drop_box_witness_mode",
                default_value="closest",
                choices=["off", "closest", "all"],
                description="Witness diagnostico da distancia ate a caixa.",
            ),
            DeclareLaunchArgument(
                "drop_box_witness_topic",
                default_value="/drop_box/witness_markers",
                description="Topico do witness diagnostico da caixa.",
            ),
            DeclareLaunchArgument(
                "distance_backend",
                default_value=DEFAULT_DISTANCE_BACKEND,
                description=(
                    "Backend de distancia das CBFs (exclusivamente 'uaibot'; "
                    "'analytic' foi removido). Use uaibot_distance_h/eps para "
                    "alternar GAP (h>0, eps>0) vs Euclidiano (h=0, eps=0)."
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
                description=(
                    "Modo da autocolisao UAIbot no cache compartilhado "
                    "(auto/c++ usa C++ com uaibot_distance_h/eps; python usa Euclidiano)."
                ),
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
                description="Parametro de suavizacao GAP h (m) no modo C++.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_eps",
                default_value="0.0005",
                description="Parametro de suavizacao GAP eps (m) no modo C++.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_tolerance",
                default_value="0.0005",
                description="Tolerancia de convergencia (m) do backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "uaibot_distance_max_iterations",
                default_value="20",
                description="Maximo de iteracoes por par no backend UAIbot.",
            ),
            DeclareLaunchArgument(
                "require_cube_verification",
                default_value="false",
                choices=["true", "false"],
                description=(
                    "Opt-in: reprova ensaios de manipulacao se a verificacao "
                    "fisica do cubo falhar mesmo com sucesso cinematico."
                ),
            ),
            DeclareLaunchArgument(
                "max_control_duration",
                default_value="30.0",
                description="Limite de convergencia em segundos simulados.",
            ),
            DeclareLaunchArgument(
                "max_wall_control_duration",
                default_value="180.0",
                description="Limite absoluto de seguranca em segundos reais.",
            ),
            DeclareLaunchArgument(
                "experiment_id",
                default_value="cartesian_position_ur3e_001",
                description="Identificador registrado no resultado experimental.",
            ),
            DeclareLaunchArgument(
                "result_directory",
                default_value="/workspace/results",
                description="Diretorio dos arquivos JSON experimentais.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
