#!/usr/bin/env bash
# PROVAS (28/11): BTT2 x2, AMT, ATT I com RETAS_DESVIO=1; guarda e devolve o ~/mapas do usuario.
B=~/mapas/usuario_antes_provas; mkdir -p $B
cp -p ~/mapas/service_areas.yaml ~/mapas/pontos.yaml $B/
devolver() { cp -p $B/service_areas.yaml $B/pontos.yaml ~/mapas/; echo ">>> ~/mapas devolvido ($(date +%T))"; }
trap devolver EXIT
cp ~/mapas/arena_manual/arena_manual_service_areas.yaml ~/mapas/service_areas.yaml
cp ~/mapas/arena_manual/arena_manual_pontos.yaml ~/mapas/pontos.yaml
cd ~/sim_arena; export RETAS_DESVIO=1
for c in ${PROVAS:-btt2_1 btt2_2 amt att1}; do timeout 3000 python3 -u simular.py --cenarios cenarios_provas.yaml --lidar delta_real --sem-gui --so $c; done
