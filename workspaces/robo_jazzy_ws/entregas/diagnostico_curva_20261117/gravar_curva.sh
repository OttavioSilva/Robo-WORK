#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/marcos/robo_jazzy_ws/install/setup.bash
export ROS_DOMAIN_ID=0
bag_destino="$HOME/bags/curva_diag_$(date +%Y%m%d_%H%M%S)"
python3 /home/marcos/robo_jazzy_ws/ferramentas/gravar_diagnostico_curva.py --seconds 600 --output "$bag_destino"
