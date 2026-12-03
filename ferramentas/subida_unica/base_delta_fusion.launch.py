# FUSION_DELTA (26/11): base para o mapa desenhado ~/mapas/arena_fusion com o Delta-2D.
# Igual ao base.launch.py, sem slam_toolbox: /map e map->odom vem do map_server + AMCL (localizacao_amcl.launch.py,
# que tambem sobe vigia_localizacao e bloqueios_rota).
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    home = Path.home()
    actions = []
    for package, filename in [("robo_hardware", "hardware.launch.py"),
                              ("robo_lidar", "lidar_filter.launch.py"),
                              ("robo_localization", "localization.launch.py")]:
        launch_file = Path(get_package_share_directory(package)) / "launch" / filename
        actions.append(GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)))]))
    actions.append(ExecuteProcess(name="mapa_limpo", output="screen", respawn=True, respawn_delay=2.0,
                                  cmd=["python3", "-u", str(home / "robo_jazzy_ws/ferramentas/subida_unica/mapa_limpo.py")]))
    return LaunchDescription(actions)
