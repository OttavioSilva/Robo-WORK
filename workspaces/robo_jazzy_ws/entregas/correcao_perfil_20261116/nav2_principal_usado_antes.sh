source /opt/ros/jazzy/setup.bash
source /home/marcos/robo_jazzy_ws/install_nav2_principal/setup.bash
source /home/marcos/Robo-WORK/install_retirada_fita_20261113/robo_virtual_wall/share/robo_virtual_wall/package.bash
export ROS_DOMAIN_ID=0
set -e
bash /home/marcos/robo_jazzy_ws/ferramentas/iniciar_supervisor_validado.sh observar --validar
python3 - <<'CONFIG'
from pathlib import Path
import yaml
from robo_virtual_wall.nav_config import add_tape_filters
base=yaml.safe_load(Path('/home/marcos/robo_jazzy_ws/install_nav2_principal/robo_navigation/share/robo_navigation/config/nav2_params_principal.yaml').read_text())
overlay=yaml.safe_load(Path('/home/marcos/Robo-WORK/src/robo_navigation/config/virtual_wall_filters.yaml').read_text())
Path('/home/marcos/logs/reabertura_20261116_100105/nav2_com_fita.yaml').write_text(yaml.safe_dump(add_tape_filters(base,overlay),sort_keys=False))
CONFIG
echo 'Aguardando mapa, IMU/odometria, LiDAR e TF recentes para iniciar o Nav2.'
until python3 '/home/marcos/logs/reabertura_20261116_100105/aguardar_base.py'; do
 echo 'Base ainda indisponivel. Confira USB/Arduino e LiDAR. Nova verificacao em 5 segundos.'
 sleep 5
done
python3 '/home/marcos/logs/reabertura_20261116_100105/ativar_giro.py' &
exec ros2 launch /home/marcos/robo_jazzy_ws/src/robo_navigation/launch/navigation.launch.py nav2_principal:=true supervisor_modo:=observar params_file:=/home/marcos/logs/reabertura_20261116_100105/nav2_com_fita.yaml bt_xml:=/home/marcos/robo_jazzy_ws/install_nav2_principal/robo_navigation/share/robo_navigation/behavior_trees/navigate_to_pose_principal.xml
