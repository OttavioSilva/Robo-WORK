#!/usr/bin/env bash
# TREINO_100 (27/11): roda os 10 lotes (cenarios_treino.yaml) e no fim DEVOLVE os arquivos do usuario em ~/mapas.
B=~/mapas/usuario_antes_treino100
devolver() { cp -p $B/service_areas.yaml ~/mapas/service_areas.yaml; cp -p $B/pontos.yaml ~/mapas/pontos.yaml; echo ">>> ~/mapas devolvido ($(date +%T))"; }
trap devolver EXIT
cp -p ~/mapas/service_areas.yaml $B/service_areas.yaml; cp -p ~/mapas/pontos.yaml $B/pontos.yaml   # guarda o estado atual do usuario
cp ~/mapas/arena_manual/arena_manual_service_areas.yaml ~/mapas/service_areas.yaml
cp ~/mapas/arena_manual/arena_manual_pontos.yaml ~/mapas/pontos.yaml
cd ~/sim_arena
for k in $(seq -w 1 10); do
  timeout 3000 python3 -u simular.py --cenarios cenarios_treino.yaml --lidar delta_real --sem-gui --so r$k
done
