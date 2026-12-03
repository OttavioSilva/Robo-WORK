#!/usr/bin/env bash
# SUBIR_NAV (26/11 noite): MESMOS comandos do abrir_manual_delta.sh (BASE | AMCL | NAV2), mas sem gnome-terminal:
# cada parte roda em segundo plano com log em $LOG. Chamado pelo painel_robo.py. Ctrl+C/SIGTERM para tudo.
# Uso: subir_nav.sh [1|2] [pasta_de_log] [pasta_do_mapa]   (MAPA_TESTE: pasta com arena.yaml, <nome>_pontos.yaml, <nome>_service_areas.yaml)
CAIXA=${1:-2}; LOG=${2:-~/logs/nav_painel_$(date +%Y%m%d_%H%M%S)}; mkdir -p "$LOG"
F=${3:-$HOME/mapas/arena_manual}; N=$(basename $F); S=~/robo_jazzy_ws/ferramentas/subida_unica
source /opt/ros/jazzy/setup.bash; source ~/robo_jazzy_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONUNBUFFERED=1
# DOMINIO_0: so conta processos do dominio 0 (a simulacao roda no 77 e nao e o robo)
DUP=$(for p in $(pgrep -f "[a]sync_slam|[h]ardware_bridge_node|[b]t_navigator|[m]2m2_bridge|[n]av2_amcl"); do
  d=$(tr '\0' '\n' < /proc/$p/environ 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p'); c=$(cat /proc/$p/comm 2>/dev/null); [[ $c == bash || $c == sh ]] && continue; [ "${d:-0}" = 0 ] && ps -o pid=,args= -p $p | cut -c1-90; done)
[ -n "$DUP" ] && { echo "!!! Ja tem robo rodando no dominio 0. Feche antes:"; echo "$DUP"; exit 1; }
PORTA=$(awk '$1=="serial_port:"{print $2}' ~/robo_jazzy_ws/src/robo_hardware/config/hardware.yaml)
[[ -e "$PORTA" ]] || { echo "!!! Base nao encontrada em $PORTA"; ls /dev/serial/by-path/ 2>/dev/null; exit 1; }
for f in $F/arena.yaml $F/${N}_pontos.yaml $F/${N}_service_areas.yaml; do [ -f $f ] || { echo "!!! falta $f"; exit 1; }; done
H=$(date +%H%M%S)
for n in service_areas pontos; do cp ~/mapas/$n.yaml ~/mapas/$n.yaml.bak_manual_$H; cp $F/${N}_$n.yaml ~/mapas/$n.yaml; done
[[ $CAIXA == 2 ]] && python3 -c "import yaml,os;p=os.path.expanduser('~/mapas/pontos.yaml');d=yaml.safe_load(open(p));q=d['pontos'];q['START']=dict(q['START_2']);q['FINISH']=dict(q['START_2']);open(p,'w').write(yaml.safe_dump(d))"
read X Y TH < <(python3 -c "import yaml;p=yaml.safe_load(open('$F/${N}_pontos.yaml'))['pontos']['START' if '$CAIXA'=='1' else 'START_2'];print(p['x'],p['y'],p['yaw'])")
echo ">>> mapa $F | START caixa $CAIXA ($X, $Y, $TH rad) | logs $LOG"
PIDS=()
parar() { trap - INT TERM EXIT HUP; for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done; sleep 6
  for p in "${PIDS[@]}"; do kill -TERM -- -$p 2>/dev/null; done; sleep 2; for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done; echo "nav parada"; exit 0; }
trap parar INT TERM EXIT HUP
sobe() { n=$1; shift; setsid "$@" > $LOG/$n.log 2>&1 & PIDS+=($!); echo ">>> $n (pid $!)"; }
sobe base ros2 launch $S/base_delta_fusion.launch.py
sleep 10
sobe amcl ros2 launch robo_navigation localizacao_amcl.launch.py recuperar:=false mapa:=$F/arena.yaml params:=$S/amcl_fusion_delta.yaml x:=$X y:=$Y yaw:=$TH
sleep 6
sobe nav2 bash ~/robo_jazzy_ws/entregas/correcao_perfil_20261116/nav2_legado_com_fita.sh
echo ">>> NAV SUBINDO"
wait
