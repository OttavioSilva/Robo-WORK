#!/usr/bin/env bash
# VARREDURA (27/11): tela da garra por varredura em http://localhost:8092. Rode DEPOIS da garra (painel ou garra.sh).
# So ver a tela, sem robo:  ~/MISSAO_TAREFA/varredura.sh --simular
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
(sleep 3; xdg-open http://localhost:8092 >/dev/null 2>&1) &
exec python3 ~/robo_work_teste/garra/scripts/varredura_web.py "$@"
