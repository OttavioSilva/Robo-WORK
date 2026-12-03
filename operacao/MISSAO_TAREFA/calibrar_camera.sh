#!/usr/bin/env bash
# CALIBRAR_CAMERA (28/11): fecha a camera da garra, calibra a posicao da webcam (cubos NO CHAO) e religa.
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1 DISPLAY=${DISPLAY:-:0} GARRA_CAM_RES=1280x720
J=~/.config/garra/camera_montagem.json
[ -f $J ] && cp $J $J.bak_$(date +%Y%m%d_%H%M%S)
fechar() { for p in $(pgrep -f "^/usr/bin/python3 .*(ros2 launch garra_coleta camera_cubo|lib/garra_coleta/camera_cubo)"); do kill $p 2>/dev/null; done; }
religar() { L=$(ls -dt ~/logs/garra_treino_* | head -1); setsid ros2 launch garra_coleta camera_cubo.launch.py apoio:=0.05 >> $L/camera.log 2>&1 < /dev/null &
  echo ">>> camera religada. Na tela :8092 clique na mesa certa de novo."; }
trap religar EXIT
fechar; sleep 3
if [ -n "$2" ]; then   # automatico: calibrar_camera.sh X_cm Y_cm [--mesa-cm H] [--so-olhar]
  python3 ~/robo_work_teste/garra/scripts/calibrar_auto.py "$@"; exit $?
fi
echo "NA JANELA: espere as leituras; depois K (um cubo so, medido com a trena) e digite no terminal; S salva; Q sai."
python3 ~/robo_work_teste/garra/scripts/calibrar_camera.py --ignorar 256 11
