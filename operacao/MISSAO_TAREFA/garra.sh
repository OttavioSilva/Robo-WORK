#!/usr/bin/env bash
# Garra no dominio 42 (mesa 15 cm, painel :8091). Ctrl+C para tudo.
source /opt/ros/jazzy/setup.bash; source ~/robo_work_teste/garra/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1 DISPLAY=${DISPLAY:-:0}
export GARRA_PORTA=/dev/serial/by-path/pci-0000:00:14.0-usb-0:3.3:1.0-port0 GARRA_CAM_RES=1280x720
[ -e "$GARRA_PORTA" ] || { echo "!!! Garra nao encontrada em $GARRA_PORTA"; ls /dev/serial/by-path/; exit 1; }
if pgrep -f "[m]ove_group|[r]os2_control_node|garra_coleta/(pegar_cubo|alcance_cubo|camera_cubo|plataforma_y)" >/dev/null; then echo "!!! Ja tem garra rodando (feche antes):"; pgrep -af "[m]ove_group|[r]os2_control_node|[g]arra_coleta/" | cut -c1-90; exit 1; fi
L=~/logs/garra_treino_$(date +%Y%m%d_%H%M%S); mkdir -p $L
PIDS=()
sobe() { n=$1; shift; setsid "$@" > $L/$n.log 2>&1 & PIDS+=($!); echo ">>> $n"; }
parar() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -TERM -- -$p 2>/dev/null; done; sleep 3; for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done; pkill -f "[p]lataforma_y --y-min"; echo "garra parada"; }
trap parar INT TERM EXIT HUP
sobe garra ros2 launch garra_moveit_config garra_real.launch.py use_rviz:=false
for i in $(seq 45); do grep -q "You can start planning now" $L/garra.log && break; sleep 2; done
sobe pegar ros2 launch garra_coleta pegar_cubo.launch.py
sobe camera ros2 launch garra_coleta camera_cubo.launch.py apoio:=0.15
sobe plataforma ros2 run garra_coleta plataforma_y --malha-aberta --ref-s 8.5 --y-min -0.140   # MALHA_ABERTA 27/11: sem tag
sobe alcance ros2 run garra_coleta alcance_cubo --plataforma --folga-x 0.06   # FOLGA_X 27/11: mesa 5 cm
# COR_E_ENTREGA: tela da varredura (a missao pega por ela) e plataforma pela camera
sobe varredura python3 -u $HOME/robo_work_teste/garra/scripts/varredura_web.py
(for i in $(seq 8); do sleep 5; pgrep -f "[p]lataforma_y --y-min [-0-9.]+ --y-max" >/dev/null && break
   curl -s -m 20 -H "Content-Type: application/json" -d "{}" localhost:8092/usar_camera; echo; done) > $L/usar_camera.log 2>&1 &
touch /tmp/garra_pronta_$$; echo "=== GARRA PRONTA (painel http://localhost:8091) ==="
python3 ~/robo_work_teste/garra/scripts/painel_garra_web.py 2>&1 | tee $L/painel.log
