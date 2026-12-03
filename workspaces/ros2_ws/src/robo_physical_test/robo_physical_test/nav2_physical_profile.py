"""Gera o perfil MPPI fisico a partir da configuracao ja validada."""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def _build_params() -> str:
    """Reusa o perfil MPPI instalado e amplia a janela para a meta de 5 m."""
    try:
        from robo_navigation.nav2_profile import build_params

        source = build_params(
            "slam",
            debug=False,
            use_sim_time=False,
            controller="mppi",
        )
    except (ImportError, TypeError) as error:
        raise RuntimeError(
            "robo_navigation nao possui o perfil MPPI validado. "
            "Reinstale o pacote MPPI usado no teste do Gazebo."
        ) from error

    with open(source, "r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}

    # A meta esta a 5 m. Uma janela global de 8 m deixaria o destino fora do
    # costmap no inicio; 20 x 8 m cobre todo o ambiente fisico desenhado.
    global_parameters = data["global_costmap"]["global_costmap"][
        "ros__parameters"
    ]
    global_parameters["width"] = 20
    global_parameters["height"] = 8

    # O MPPI usado no Gazebo podia escolher comandos muito pequenos porque o
    # simulador responde desde velocidades proximas de zero. A base real tem
    # uma zona morta: no primeiro ensaio fisico o maior vx foi somente
    # 0,003 m/s, o firmware manteve PWM zero e o progress checker abortou a
    # meta. Este critico atua apenas sobre vx e faz o otimizador preferir uma
    # velocidade longitudinal fisicamente util. vy e wz ficam em zero para
    # nao introduzir deriva lateral ou giro em uma rota reta.
    follow_path = data["controller_server"]["ros__parameters"]["FollowPath"]
    critics = list(follow_path.get("critics", []))
    if "VelocityDeadbandCritic" not in critics:
        insert_at = (
            critics.index("TwirlingCritic")
            if "TwirlingCritic" in critics
            else len(critics)
        )
        critics.insert(insert_at, "VelocityDeadbandCritic")
    follow_path["critics"] = critics
    follow_path["VelocityDeadbandCritic"] = {
        "enabled": True,
        "cost_power": 1,
        "cost_weight": 35.0,
        "deadband_velocities": [0.03, 0.0, 0.0],
    }

    # Quando a odometria LiDAR troca sua referencia, /scan_slam_stable pode
    # pausar brevemente. No ensaio real map->base_link chegou a 0,891 s de
    # idade e o limite antigo de 0,5/0,8 s abortou uma navegacao saudavel.
    # Dois segundos mantem Nav2 funcional durante essa pausa; o gate externo
    # continua mais restritivo e cancela apos 2,5 s de atraso persistente.
    follow_path["transform_tolerance"] = 2.0
    data["bt_navigator"]["ros__parameters"]["transform_tolerance"] = 2.0
    data["local_costmap"]["local_costmap"]["ros__parameters"][
        "transform_tolerance"
    ] = 2.0
    data["global_costmap"]["global_costmap"]["ros__parameters"][
        "transform_tolerance"
    ] = 2.0

    # Mantem o tempo real e o mesmo watchdog do LiDAR usado no gate fisico.
    for value in data.values():
        if isinstance(value, dict):
            parameters = value.get("ros__parameters")
            if isinstance(parameters, dict):
                parameters["use_sim_time"] = False
    collision = data.get("collision_monitor", {}).get("ros__parameters", {})
    collision["source_timeout"] = 0.8

    output = os.path.join(
        tempfile.gettempdir(), "robo_nav2_slam_mppi_physical_params.yaml"
    )
    with open(output, "w", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    return output


def _server(package, executable, name, params, remappings):
    return Node(
        package=package,
        executable=executable,
        name=name,
        output="screen",
        parameters=[params],
        arguments=["--ros-args", "--log-level", "info"],
        remappings=remappings,
    )


def generate_launch_description() -> LaunchDescription:
    params = _build_params()
    tf_remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]
    nav_remaps = tf_remaps + [("cmd_vel", "cmd_vel_nav")]
    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "bt_navigator",
        "velocity_smoother",
        "collision_monitor",
    ]

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            _server(
                "nav2_controller",
                "controller_server",
                "controller_server",
                params,
                nav_remaps,
            ),
            _server(
                "nav2_planner",
                "planner_server",
                "planner_server",
                params,
                tf_remaps,
            ),
            _server(
                "nav2_bt_navigator",
                "bt_navigator",
                "bt_navigator",
                params,
                tf_remaps,
            ),
            _server(
                "nav2_velocity_smoother",
                "velocity_smoother",
                "velocity_smoother",
                params,
                nav_remaps,
            ),
            _server(
                "nav2_collision_monitor",
                "collision_monitor",
                "collision_monitor",
                params,
                tf_remaps,
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    params,
                    {
                        "use_sim_time": False,
                        "autostart": True,
                        "node_names": lifecycle_nodes,
                    },
                ],
                arguments=["--ros-args", "--log-level", "info"],
            ),
        ]
    )
