#!/usr/bin/env bash
# PLATAFORMA_CAMERA (28/11): troca o plataforma_y por tempo pelo modo com CAMERA, com os limites calibrados.
# Uso: plataforma_camera.sh Y_MIN Y_MAX   (a tela :8092 chama sozinha)
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
[ -n "$2" ] || { echo "faltam os limites"; exit 1; }
for p in $(pgrep -f "^/usr/bin/python3 .*(ros2 run garra_coleta plataforma_y|lib/garra_coleta/plataforma_y)"); do kill $p; done
sleep 1
setsid ros2 run garra_coleta plataforma_y --y-min "$1" --y-max "$2" >> ~/logs/plataforma_camera.log 2>&1 < /dev/null &
