#!/usr/bin/env bash
# Coloque UM arquivo .yaml da tarefa nesta pasta e rode: ~/MISSAO_TAREFA/rodar_missao.sh
# (pode dar duplo clique / Enter). Usa o .yaml mais novo da pasta. Antes: arena + garra ja abertas.
D=$(dirname "$(readlink -f "$0")")
source /opt/ros/jazzy/setup.bash; source ~/robo_jazzy_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
T=$(ls -t "$D"/*.yaml "$D"/*.yml 2>/dev/null | head -1)
[ -n "$T" ] || { echo "!!! Nenhum .yaml em $D"; read -p "Enter para sair"; exit 1; }
M=~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py
echo ">>> Tarefa: $T"; echo; python3 "$M" "$T" --so-plano || { read -p "!!! Tarefa com problema (veja acima). Enter para sair"; exit 1; }; echo
read -p ">>> ENTER para o robo fazer a missao (Ctrl+C cancela) " _
LOG=~/logs/missao_tarefa_$(date +%Y%m%d_%H%M%S).log
ROTA=${LOG%.log}_rota.csv
python3 "$D/gravar_rota.py" "$ROTA" > /dev/null 2>&1 & GR=$!
python3 "$M" "$T" --sem-manipulacao "$@" 2>&1 | tee "$LOG"
kill -INT $GR 2>/dev/null; sleep 1; kill $GR 2>/dev/null
echo; echo "Log: $LOG"
PNG=$(python3 "$D/mapa_da_missao.py" "$ROTA" 2>/dev/null) && { echo "Mapa da rota: $PNG"; cp "$PNG" "$D/ultima_rota.png"; setsid xdg-open "$D/ultima_rota.png" >/dev/null 2>&1 & }
read -p "Enter para fechar"
