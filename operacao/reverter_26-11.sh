#!/usr/bin/env bash
# Desfaz os 6 patches de 26/11 (ordem inversa) e recompila. Depois: reiniciar o terminal NAV2.
# Uso: bash ~/reverter_26-11.sh            (todos)
#      bash ~/reverter_26-11.sh inflacao_meio planner_livre_v2   (so alguns)
P=~/robo_jazzy_ws/ferramentas/patches
TODOS="vao_zero_rapido retas_rapido inflacao_meio quina_margem recuo_k_rodas planner_livre_v2"
for n in ${@:-$TODOS}; do echo ">>> $n"; python3 $P/aplicar_$n.py --desfazer || exit 1; done
cd ~/robo_jazzy_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select robo_navigation 2>&1 | tail -1
echo "Pronto. Reinicie o terminal NAV2."
