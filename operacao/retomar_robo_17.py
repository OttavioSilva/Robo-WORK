#!/usr/bin/env python3
"""Reabrir no desktop do robo; sem goals ou comandos de velocidade."""
import os, subprocess, datetime, shlex
from pathlib import Path
root=Path('/home/marcos')
# Verifica acesso grafico antes de iniciar qualquer processo ROS.
subprocess.run(['gnome-terminal','--title=Robo-WORK — Retomada','--','bash','-lc','echo Retomada preparada; exec bash'],check=True)
log=root/'logs'/('retomada_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
log.mkdir(parents=True)
env='source /opt/ros/jazzy/setup.bash; source /home/marcos/robo_jazzy_ws/install/setup.bash; export ROS_DOMAIN_ID=0; '
commands=[
('Ponte','bash ~/Robo-WORK/terminais/01-hardware.sh'),
('Filtro LiDAR','bash ~/Robo-WORK/terminais/02-lidar.sh'),
('Odometria','bash ~/Robo-WORK/terminais/03-localizacao.sh'),
('SLAM mapping','bash ~/Robo-WORK/terminais/04-mapeamento.sh'),
('Camera e parede virtual','bash ~/logs/reabertura_20261116_100105/parede.sh'),
('Nav2 legado','bash ~/robo_jazzy_ws/entregas/correcao_perfil_20261116/nav2_legado_com_fita.sh'),
('RViz','bash ~/logs/reabertura_20261116_100105/rviz.sh'),
('WS salvas',env+'python3 ~/robo_jazzy_ws/src/robo_navigation/scripts/marcar_mesa.py --mostrar'),
('Cadastro WS',env+'python3 ~/robo_jazzy_ws/src/robo_navigation/scripts/marcar_mesa.py --listar'),
('Arena — carregar',env+"ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph '{filename: /home/marcos/mapas/arena_11-11_1938, match_type: 2, initial_pose: {x: 0.018, y: -0.007, theta: 0.043}}'"),
]
for i,(title,command) in enumerate(commands):
    shell='set -o pipefail; '+command+' 2>&1 | tee '+shlex.quote(str(log/(str(i)+'.log')))+'; exec bash'
    subprocess.run(['gnome-terminal','--window','--title=Robo-WORK — '+title,'--','bash','-lc',shell],check=True)
print('Logs:',log)
