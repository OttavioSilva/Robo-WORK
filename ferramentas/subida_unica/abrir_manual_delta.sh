#!/usr/bin/env bash
# MANUAL_DELTA (26/11): mapa grande desenhado (~/mapas/arena_manual) + AMCL, com o Delta-2D.
# 4 terminais: BASE | AMCL | NAV2 | RVIZ. Nao manda goal nem velocidade.
# Robo numa das caixas START (1 = de cima, 2 = de baixo), de frente para +x (leste). Uso: abrir_manual_delta.sh [1|2]
# Troca ~/mapas/service_areas.yaml e pontos.yaml pelos da Fusion (backup .bak_manual_<hora>).
set -e
CAIXA=${1:-1}; F=~/mapas/arena_manual; S=~/robo_jazzy_ws/ferramentas/subida_unica
LOG=~/logs/manual_delta_$(date +%Y%m%d_%H%M%S); mkdir -p "$LOG"
AMB="source /opt/ros/jazzy/setup.bash; source ~/robo_jazzy_ws/install/setup.bash; export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1"
if pgrep -f "[a]sync_slam|[h]ardware_bridge_node|[b]t_navigator|[m]2m2_bridge|[n]av2_amcl" >/dev/null; then echo "!!! Ja tem robo rodando. Feche antes."; exit 1; fi
PORTA=$(awk '$1=="serial_port:"{print $2}' ~/robo_jazzy_ws/src/robo_hardware/config/hardware.yaml)
[[ -e "$PORTA" ]] || { echo "!!! Base nao encontrada em $PORTA. Portas presentes:"; ls /dev/serial/by-path/ 2>/dev/null || echo "   nenhuma"; exit 1; }
for f in $F/arena.yaml $F/arena_manual_pontos.yaml $F/arena_manual_service_areas.yaml; do [ -f $f ] || { echo "!!! falta $f"; exit 1; }; done
H=$(date +%H%M%S)
for n in service_areas pontos; do
  cp ~/mapas/$n.yaml ~/mapas/$n.yaml.bak_manual_$H
  cp $F/arena_manual_$n.yaml ~/mapas/$n.yaml
done
# CAIXA_VIGIA (26/11): o vigia forca o AMCL no START do pontos.yaml; com a caixa 2, START/FINISH = START_2
[[ $CAIXA == 2 ]] && python3 -c "import yaml,os;p=os.path.expanduser('~/mapas/pontos.yaml');d=yaml.safe_load(open(p));q=d['pontos'];q['START']=dict(q['START_2']);q['FINISH']=dict(q['START_2']);open(p,'w').write(yaml.safe_dump(d))"
read X Y TH < <(python3 -c "import yaml;p=yaml.safe_load(open('$F/arena_manual_pontos.yaml'))['pontos']['START' if '$CAIXA'=='1' else 'START_2'];print(p['x'],p['y'],p['yaw'])")
echo ">>> START caixa $CAIXA ($X, $Y, $TH rad)"
gnome-terminal --title="BASE DELTA (manual)" -- bash -c "$AMB; ros2 launch $S/base_delta_fusion.launch.py 2>&1 | tee $LOG/base.log; exec bash"
sleep 10
gnome-terminal --title="AMCL (manual)" -- bash -c "$AMB; ros2 launch robo_navigation localizacao_amcl.launch.py recuperar:=false mapa:=$F/arena.yaml params:=$S/amcl_fusion_delta.yaml x:=$X y:=$Y yaw:=$TH 2>&1 | tee $LOG/amcl.log; exec bash"
sleep 6
gnome-terminal --title="NAV2" -- bash -c "$AMB; bash ~/robo_jazzy_ws/entregas/correcao_perfil_20261116/nav2_legado_com_fita.sh 2>&1 | tee $LOG/nav2.log; exec bash"
sleep 3
gnome-terminal --title="RVIZ" -- bash -c "bash ~/logs/reabertura_20261116_100105/rviz.sh 2>&1 | tee $LOG/rviz.log; exec bash"
echo "Logs: $LOG"
echo "Para voltar o ~/mapas: cp ~/mapas/service_areas.yaml.bak_manual_$H ~/mapas/service_areas.yaml; cp ~/mapas/pontos.yaml.bak_manual_$H ~/mapas/pontos.yaml"
