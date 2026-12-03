#!/usr/bin/env bash
# Abre o PAINEL DO ROBO (sobe o servidor se nao estiver rodando) no navegador. Atalho "PAINEL ROBO" no Desktop.
D=/home/marcos/MISSAO_TAREFA; export DISPLAY=${DISPLAY:-:0}
if ! curl -s -m 1 localhost:8095/estado >/dev/null; then
  setsid python3 $D/painel_robo.py > /home/marcos/logs/painel/servidor.log 2>&1 < /dev/null &
  for i in $(seq 20); do curl -s -m 1 localhost:8095/estado >/dev/null && break; sleep 0.3; done
fi
xdg-open http://localhost:8095 >/dev/null 2>&1 &
