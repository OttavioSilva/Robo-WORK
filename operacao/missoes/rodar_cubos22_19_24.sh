#!/usr/bin/env bash
# Cubos 19, 22, 24: MESA2 -> MESA1 (arena_fusion). Antes: abrir_fusion_delta.sh e MISSAO_TAREFA/garra.sh abertos.
source /opt/ros/jazzy/setup.bash; source ~/robo_jazzy_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
M=~/robo_jazzy_ws/ferramentas/missao/missao_tarefa_garra.py
T=~/missoes/cubos22_19_24_mesa2_para_mesa1.yaml
grep -q '^  MESA2:' ~/mapas/service_areas.yaml || { echo "!!! O mapa carregado nao e o pequeno. Suba com abrir_fusion_delta.sh"; exit 1; }
python3 $M $T --so-plano || exit 1
read -p ">>> ENTER para o robo andar e o braco se mover (Ctrl+C cancela) " _
python3 $M $T "$@" 2>&1 | tee ~/logs/missao_cubos_$(date +%Y%m%d_%H%M%S).log
