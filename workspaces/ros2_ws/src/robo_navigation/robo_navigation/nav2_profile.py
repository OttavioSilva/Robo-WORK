"""Monta os parametros e inicia somente o nucleo Nav2 usado pelo robo.

Este launch deliberadamente nao inicia route_server, docking_server,
following_server, smoother_server, behavior_server ou waypoint_follower.
Os Behavior Trees do projeto usam apenas planejamento e seguimento de rota.
"""

import copy
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def _deep_merge(base, override):
    """Mescla dicionarios sem apagar parametros nao sobrescritos."""
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_merge(base[key], value)
        else:
            # O parser de parametros do ROS 2 nao aceita aliases YAML no
            # arquivo final. Cada ramo recebe uma copia independente.
            base[key] = copy.deepcopy(value)
    return base


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _set_sim_time(value, enabled):
    if not isinstance(value, dict):
        return
    parameters = value.get("ros__parameters")
    if isinstance(parameters, dict):
        parameters["use_sim_time"] = bool(enabled)
    for child in value.values():
        _set_sim_time(child, enabled)


def _normalize_costmap_geometry(data):
    """Remove geometrias herdadas que disputariam prioridade no costmap."""
    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = data["global_costmap"]["global_costmap"][
        "ros__parameters"
    ]
    if "footprint" in local:
        local.pop("robot_radius", None)
    if "robot_radius" in global_costmap:
        global_costmap.pop("footprint", None)


def _set_global_costmap_dimensions(data, dimensions):
    """Sobrescreve somente a janela global quando um launch pedir."""
    if dimensions is None:
        return ""
    if len(dimensions) != 2:
        raise ValueError(
            "global_costmap_dimensions deve conter largura e altura"
        )
    numeric = tuple(float(value) for value in dimensions)
    if any(value <= 0.0 for value in numeric):
        raise ValueError("Dimensoes do costmap global devem ser positivas")
    if any(not value.is_integer() for value in numeric):
        raise ValueError(
            "Nav2 Jazzy exige width e height inteiros no costmap"
        )
    # Costmap2DROS declara width e height como parametros INTEGER. Mesmo
    # valores integrais escritos como 20.0 fazem o rclcpp abortar por tipo.
    width, height = (int(value) for value in numeric)
    parameters = data["global_costmap"]["global_costmap"][
        "ros__parameters"
    ]
    parameters["width"] = width
    parameters["height"] = height
    return f"_{width}x{height}"


def _replace_controller(data, navigation_share, controller, debug):
    """Instala um FollowPath completo, sem parametros do outro controlador."""
    if controller not in ("dwb", "mppi"):
        raise ValueError(f"Controlador Nav2 desconhecido: {controller}")
    if debug and controller != "dwb":
        raise ValueError("navigation_debug esta disponivel somente para DWB")

    filename = "nav2_common.yaml" if controller == "dwb" else "nav2_mppi.yaml"
    overlay = _load_yaml(os.path.join(navigation_share, "config", filename))
    follow_path = copy.deepcopy(
        overlay["controller_server"]["ros__parameters"]["FollowPath"]
    )
    if debug:
        debug_overlay = _load_yaml(
            os.path.join(navigation_share, "config", "nav2_debug.yaml")
        )
        _deep_merge(
            follow_path,
            debug_overlay["controller_server"]["ros__parameters"][
                "FollowPath"
            ],
        )
    data["controller_server"]["ros__parameters"]["FollowPath"] = follow_path


def build_params(
    profile,
    debug=False,
    use_sim_time=False,
    controller="dwb",
    global_costmap_dimensions=None,
):
    if profile not in ("odom", "slam"):
        raise ValueError(f"Perfil Nav2 desconhecido: {profile}")

    bringup_share = get_package_share_directory("nav2_bringup")
    navigation_share = get_package_share_directory("robo_navigation")

    data = _load_yaml(
        os.path.join(bringup_share, "params", "nav2_params.yaml")
    )
    names = ["nav2_common.yaml", f"nav2_{profile}.yaml"]
    for name in names:
        overlay = _load_yaml(os.path.join(navigation_share, "config", name))
        _deep_merge(data, overlay)
    # nav2_bringup traz MPPI por padrao e _deep_merge preservaria chaves
    # antigas. A substituicao atomica impede que DWB e MPPI compartilhem um
    # namespace hibrido e torna a selecao reversivel.
    _replace_controller(data, navigation_share, controller, debug)
    _normalize_costmap_geometry(data)
    costmap_suffix = _set_global_costmap_dimensions(
        data, global_costmap_dimensions
    )

    bt_xml = os.path.join(
        navigation_share,
        "behavior_trees",
        "navigate_to_pose_no_recovery.xml",
    )
    through_poses_bt_xml = os.path.join(
        navigation_share,
        "behavior_trees",
        "navigate_through_poses_no_recovery.xml",
    )
    data["bt_navigator"]["ros__parameters"][
        "default_nav_to_pose_bt_xml"
    ] = bt_xml
    data["bt_navigator"]["ros__parameters"][
        "default_nav_through_poses_bt_xml"
    ] = through_poses_bt_xml
    _set_sim_time(data, use_sim_time)

    filename = (
        f"robo_nav2_{profile}_{controller}"
        f"{'_debug' if debug else ''}"
        f"{'_sim' if use_sim_time else ''}"
        f"{costmap_suffix}_params.yaml"
    )
    output = os.path.join(tempfile.gettempdir(), filename)
    with open(output, "w", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, sort_keys=False)
    return output


def _server_node(package, executable, name, params_file, remappings):
    return Node(
        package=package,
        executable=executable,
        name=name,
        output="screen",
        parameters=[params_file],
        arguments=["--ros-args", "--log-level", "info"],
        remappings=remappings,
    )


def generate_profile_launch(
    profile,
    debug=False,
    use_sim_time=False,
    final_cmd_vel_topic="cmd_vel",
    controller="dwb",
    global_costmap_dimensions=None,
):
    """Inicia o nucleo minimo e uma unica cadeia segura de velocidade."""
    params_file = build_params(
        profile,
        debug=debug,
        use_sim_time=use_sim_time,
        controller=controller,
        global_costmap_dimensions=global_costmap_dimensions,
    )

    tf_remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    nav_cmd_remappings = tf_remappings + [("cmd_vel", "cmd_vel_nav")]
    collision_remappings = list(tf_remappings)
    if final_cmd_vel_topic not in ("cmd_vel", "/cmd_vel"):
        collision_remappings.append(("cmd_vel", final_cmd_vel_topic))

    lifecycle_nodes = [
        "controller_server",
        "planner_server",
        "bt_navigator",
        "velocity_smoother",
        "collision_monitor",
    ]

    return LaunchDescription([
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        _server_node(
            "nav2_controller",
            "controller_server",
            "controller_server",
            params_file,
            nav_cmd_remappings,
        ),
        _server_node(
            "nav2_planner",
            "planner_server",
            "planner_server",
            params_file,
            tf_remappings,
        ),
        _server_node(
            "nav2_bt_navigator",
            "bt_navigator",
            "bt_navigator",
            params_file,
            tf_remappings,
        ),
        _server_node(
            "nav2_velocity_smoother",
            "velocity_smoother",
            "velocity_smoother",
            params_file,
            nav_cmd_remappings,
        ),
        _server_node(
            "nav2_collision_monitor",
            "collision_monitor",
            "collision_monitor",
            params_file,
            collision_remappings,
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[
                params_file,
                {
                    "use_sim_time": bool(use_sim_time),
                    "autostart": True,
                    "node_names": lifecycle_nodes,
                },
            ],
            arguments=["--ros-args", "--log-level", "info"],
        ),
    ])
