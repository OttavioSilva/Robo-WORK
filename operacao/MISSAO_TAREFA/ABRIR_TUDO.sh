#!/usr/bin/env bash
# Robo na CAIXA 2 (de baixo), de frente para +x. Coloque o .yaml da tarefa nesta pasta e rode isto.
# Abre: arena desenhada (BASE/AMCL/NAV2/RVIZ) + GARRA + MISSAO (pede Enter antes de andar).
D=$(dirname "$(readlink -f "$0")")
export DISPLAY=${DISPLAY:-:0}
ls "$D"/*.yaml "$D"/*.yml >/dev/null 2>&1 || { echo "!!! Coloque o .yaml da tarefa em $D"; read -p "Enter"; exit 1; }
if pgrep -f "[a]sync_slam|[h]ardware_bridge_node|[b]t_navigator|[n]av2_amcl|[s]imular.py" >/dev/null; then
  echo "!!! Ja tem robo/simulacao rodando (feche com Ctrl+C nos terminais deles):"
  pgrep -af "[a]sync_slam|[h]ardware_bridge_node|[b]t_navigator|[n]av2_amcl|[s]imular.py" | cut -c1-90; read -p "Enter"; exit 1; fi
bash ~/robo_jazzy_ws/ferramentas/subida_unica/abrir_manual_delta.sh 2 || { read -p "Falhou a arena. Enter"; exit 1; }
gnome-terminal --title="GARRA" -- bash -c "$D/garra.sh; exec bash"
echo ">>> Esperando Nav2 e garra subirem (~40 s)..."; sleep 40
gnome-terminal --title="MISSAO" -- bash -c "$D/rodar_missao.sh"
