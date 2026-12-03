#!/usr/bin/env bash
# CAMERA_AUTO (28/11): so a camera (dominio 42), para reconhecer cubos sem o braco.
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1 DISPLAY=${DISPLAY:-:0} GARRA_CAM_RES=1280x720
echo ">>> so a camera (garra desligada)"
exec ros2 launch garra_coleta camera_cubo.launch.py apoio:=0.15
