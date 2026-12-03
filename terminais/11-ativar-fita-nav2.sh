#!/usr/bin/env bash
# FITA_PRINCIPAL_20261113: base existente + perfil principal; nenhum goal.
set -eo pipefail
script_path=$(readlink -f "${BASH_SOURCE[0]}")
workspace_path=$(dirname "$(dirname "$script_path")")
mode=${1:---janela}
case "$mode" in --validar|--foreground|--rviz|--janela) ;; *) echo 'Use --validar, --foreground ou --rviz' >&2; exit 2;; esac
if [[ "$mode" == --janela ]]; then
    gnome-terminal --window --title='Fita - Nav2 principal' -- bash "$script_path" --foreground
    exit
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/robo_jazzy_ws/install_nav2_principal/setup.bash"
source "$workspace_path/install_retirada_fita_20261113/robo_virtual_wall/share/robo_virtual_wall/package.bash"
export ROS_DOMAIN_ID=0
navigation_prefix=$(ros2 pkg prefix robo_navigation)
expected_prefix="$HOME/robo_jazzy_ws/install_nav2_principal/robo_navigation"
[[ $(realpath "$navigation_prefix") == $(realpath "$expected_prefix") ]] || { echo 'Overlay Nav2 incorreto' >&2; exit 1; }
share="$navigation_prefix/share/robo_navigation"
calibration="$workspace_path/src/robo_virtual_wall/calibration/front_base_link_expanded_validated_20261113.json"
preview="$workspace_path/src/robo_virtual_wall/calibration/front_diagnostic_registered_20261113_212518.json"
self_mask=""  # SEM_MASCARA_GARRA_20261113: garra sera posicionada fora da observacao
filters="$workspace_path/src/robo_navigation/config/virtual_wall_filters.yaml"
if [[ "$mode" == --rviz ]]; then
    exec rviz2 -d "$workspace_path/src/robo_virtual_wall/config/tape_nav2_test.rviz"
fi
python3 - "$calibration" "$self_mask" "$share/config/nav2_params_principal.yaml" "$share/behavior_trees/navigate_to_pose_principal.xml" "$filters" <<'PYCFG'
import sys, yaml, xml.etree.ElementTree as ET
from pathlib import Path
from robo_virtual_wall.projection import load_calibration
from robo_virtual_wall.self_mask import SelfMask
from robo_virtual_wall.nav_config import add_tape_filters
load_calibration(Path(sys.argv[1]))
if sys.argv[2]:
    SelfMask(Path(sys.argv[2]))
base = yaml.safe_load(Path(sys.argv[3]).read_text())
overlay = yaml.safe_load(Path(sys.argv[5]).read_text())
assert base['controller_server']['ros__parameters']['FollowPath']['plugin'] == 'dwb_core::DWBLocalPlanner'
ET.parse(sys.argv[4])
merged = add_tape_filters(base, overlay)
for name in base:
    if name not in ('local_costmap', 'global_costmap'):
        assert merged[name] == base[name], name
print('Calibração ampliada SEM máscara da garra, perfil principal e BT verificados. Supervisor observar; árbitro preservado.')
PYCFG
[[ "$mode" != --validar ]] || exit 0
focus=$(v4l2-ctl -d /dev/video2 --get-ctrl=focus_automatic_continuous)
[[ "$focus" == 'focus_automatic_continuous: 0' ]] || { echo 'Foco automático ligado; conferir câmera/calibração antes de iniciar' >&2; exit 1; }
python3 "$workspace_path/ferramentas/calibracao/conferir_base_fita.py"
mapfile -t preview_pids < <(pgrep -u "$(id -u)" -f '^/usr/bin/python3 /home/marcos/Robo-WORK/(install|install_camera_nav2_20261113|install_retirada_fita_20261113)/robo_virtual_wall/lib/robo_virtual_wall/virtual_wall( |$)' || true)
if (( ${#preview_pids[@]} )); then
    kill -INT "${preview_pids[@]}"
    for attempt in 1 2 3 4 5; do
        if ! kill -0 "${preview_pids[@]}" 2>/dev/null; then break; fi
        sleep 1
    done
    if kill -0 "${preview_pids[@]}" 2>/dev/null; then echo 'A câmera anterior não encerrou' >&2; exit 1; fi
fi
exec ros2 launch robo_virtual_wall operational_tape.launch.py \
    nav2_principal:=true supervisor_modo:=observar remove_visible_missing:=true \
    homography_file:="$calibration" preview_homography_file:="$preview" \
    filters_file:="$filters" \
    params_file:="$share/config/nav2_params_principal.yaml" \
    bt_xml:="$share/behavior_trees/navigate_to_pose_principal.xml" \
    navigation_launch:="$HOME/robo_jazzy_ws/src/robo_navigation/launch/navigation.launch.py"
