#!/usr/bin/env bash
# REGISTROS v1 (27/11/2026): organiza os logs DESTE robô em ~/registros_robo, prontos para o lnav.
#
# Não apaga nem move nada fora de ~/registros_robo: só lê ~/logs, ~/.ros/log, ~/bags e o journal.
# Só considera o que foi criado a partir de DATA_INICIO (23/11/2026); o resto da máquina é ignorado.
#
#   ~/registros.sh missao                 # depois de uma missão: registra a sessão mais recente
#   ~/registros.sh missao --desde "2026-11-27 09:00" --ate "2026-11-27 11:30" [--nome x]
#   ~/registros.sh hoje                   # registra todas as sessões de hoje já encerradas
#   ~/registros.sh historico              # uma vez: registra as sessões de 23/11 até ontem
#   ~/registros.sh status                 # índice, tamanhos e espaço em disco
#   ~/registros.sh limpar [--aplicar]     # retenção; sem --aplicar só mostra o que faria
#
# Sessão = itens de ~/logs que rodaram ao mesmo tempo (ex.: subida_* + garra_*), mais os logs dos
# nós (~/.ros/log), o kernel e a lista de bags (~/bags) que cobrem o mesmo horário.
set -uo pipefail

DATA_INICIO="2026-11-23 00:00"
RAIZ=~/registros_robo
LOGS=~/logs
BAGS=~/bags
ROSLOG=${ROS_LOG_DIR:-${ROS_HOME:-$HOME/.ros}/log}
WS=~/robo_jazzy_ws
MARGEM=60          # segundos extras antes/depois de cada sessão
JUNTAR=120         # itens com menos que isso de intervalo viram a mesma sessão
RET_PASTA_DIAS=30  # limpar: pastas abertas mais velhas que isso (o .tar.gz fica)

erro() { echo "!!! $*" >&2; exit 1; }
ts() { date -d @"$1" '+%F %T'; }
mkdir -p "$RAIZ"/{missoes,historico,pacotes}
[ -f "$RAIZ/indice.tsv" ] || printf 'inicio\tfim\tsessao\tpasta\torigens\twarn\terror\tusb_disconnect\tbags\n' > "$RAIZ/indice.tsv"

# ---- itens de ~/logs: "inicio fim caminho" ---------------------------------------------------
# Uma pasta com 3+ subpastas (ex.: ~/logs/painel, do painel_robo.py) é um "contêiner": cada
# subpasta vira um item, e os arquivos soltos dele (servidor.log...) vão junto em cada sessão.
e_conteiner() { [ -d "$1" ] && [ "$(find "$1" -mindepth 1 -maxdepth 1 -type d | wc -l)" -ge 3 ]; }

candidatos() {  # desde_epoch
  local p
  find "$LOGS" -mindepth 1 -maxdepth 1 -newermt "@$1" -print0 2>/dev/null |
  while IFS= read -r -d '' p; do
    if e_conteiner "$p"; then
      find "$p" -mindepth 1 -maxdepth 1 -type d -print0  # filtrado depois pelo início
    else
      printf '%s\0' "$p"
    fi
  done
}

listar_itens() {  # desde_epoch ate_epoch
  candidatos "$1" |
  while IFS= read -r -d '' p; do
    local ini fim ant
    ini=$(stat -c %W "$p")
    if [ -d "$p" ]; then
      ant=$(find "$p" -type f -printf '%T@\n' | sort -n | head -1 | cut -d. -f1)
      fim=$(find "$p" -type f -printf '%T@\n' | sort -n | tail -1 | cut -d. -f1)
    else
      ant=$(stat -c %Y "$p"); fim=$ant
    fi
    [ -n "$fim" ] || fim=$(stat -c %Y "$p")
    if [ "${ini:-0}" -le 0 ] || { [ -n "$ant" ] && [ "$ant" -lt "$ini" ]; }; then ini=${ant:-$fim}; fi
    [ "$ini" -le "$2" ] && printf '%s %s %s\n' "$ini" "$fim" "$p"
  done | sort -n
}

# Junta itens sobrepostos em sessões: "inicio fim caminho1|caminho2|..."
agrupar() {
  awk -v j="$JUNTAR" '
    { if (n && $1 <= f + j) { if ($2 > f) f = $2; c = c "|" $3 }
      else { if (n) print i, f, c; i = $1; f = $2; c = $3; n = 1 } }
    END { if (n) print i, f, c }'
}

# ---- registrar uma sessão --------------------------------------------------------------------
registrar() {  # ini fim itens("a|b") destino nome
  local INI=$(( $1 - MARGEM )) FIM=$(( $2 + MARGEM )) ITENS=$3 DEST=$4 NOME=$5
  local D="$RAIZ/$DEST/$NOME"
  if [ -e "$D" ]; then echo "    (já registrada: $DEST/$NOME)"; return 0; fi
  local TMP; TMP=$(mktemp -d "$RAIZ/.tmp_XXXX")
  local W="$TMP/$NOME"; mkdir -p "$W"/{console,ros_log,sistema}
  echo ">>> $NOME: $(ts $INI) -> $(ts $FIM)"

  local origens="" p
  if [ -n "$ITENS" ]; then
    IFS='|' read -r -a lista <<< "$ITENS"
    local pai
    for p in "${lista[@]}"; do
      pai=$(dirname "$p")
      if [ "$pai" != "$LOGS" ]; then  # item de contêiner: console/<contêiner>/<item>
        mkdir -p "$W/console/$(basename "$pai")"
        cp -a "$p" "$W/console/$(basename "$pai")/"
        if [ ! -e "$W/console/$(basename "$pai")/.soltos" ]; then
          find "$pai" -mindepth 1 -maxdepth 1 -type f -exec cp -p {} "$W/console/$(basename "$pai")/" \;
          touch "$W/console/$(basename "$pai")/.soltos"
        fi
        origens+="$(basename "$pai")/$(basename "$p") "
      else
        cp -a "$p" "$W/console/"; origens+="$(basename "$p") "
      fi
    done
    rm -f "$W"/console/*/.soltos
  fi

  # Logs dos nós: começaram antes do fim e escreveram depois do início.
  local f ms s t n=0
  while IFS= read -r -d '' f; do
    ms=${f##*_}; ms=${ms%.log}
    [[ $ms =~ ^[0-9]{13}$ ]] && [ $((ms / 1000)) -gt "$FIM" ] && continue
    cp -p "$f" "$W/ros_log/" && n=$((n + 1))
  done < <(find "$ROSLOG" -maxdepth 1 -type f -name '*.log' -newermt "@$INI" -print0)
  for p in "$ROSLOG"/20[0-9][0-9]-*/; do
    [ -d "$p" ] || continue
    t=$(basename "$p" | cut -d- -f1-6)
    s=$(date -d "${t:0:10} ${t:11:2}:${t:14:2}:${t:17:2}" +%s 2>/dev/null) || continue
    if [ "$s" -ge "$INI" ] && [ "$s" -le "$FIM" ]; then cp -a "$p" "$W/ros_log/" && n=$((n + 1)); fi
  done

  # Kernel e USB.
  journalctl -k --since "$(ts $INI)" --until "$(ts $FIM)" -o short-iso-precise --no-pager \
    > "$W/sistema/kernel.log" 2>&1 || true
  grep -iE 'usb [0-9-]+(\.[0-9]+)*:|ch34|cp210|ftdi|ttyUSB|ttyACM|disconnect|over-current|reset' \
    "$W/sistema/kernel.log" > "$W/sistema/usb.log" || true
  local usb; usb=$(grep -ci disconnect "$W/sistema/usb.log")

  # Bags que cobrem o horário (pelo manifesto do gravar_teste.py, senão pela data da pasta).
  local bags="" b bi bf
  for b in "$BAGS"/*/; do
    [ -d "$b" ] || continue
    bi=$(stat -c %W "$b"); [ "${bi:-0}" -gt 0 ] || bi=$(stat -c %Y "$b")
    bf=$(find "$b" -maxdepth 2 -type f -printf '%T@\n' 2>/dev/null | sort -n | tail -1 | cut -d. -f1)
    [ -n "$bf" ] || bf=$bi
    if [ "$bi" -le "$FIM" ] && [ "$bf" -ge "$INI" ]; then bags+="$(basename "$b") "; fi
  done
  { echo "# Bags em $BAGS que cobrem esta sessão (não copiadas)"; for b in $bags; do echo "$BAGS/$b"; done; } > "$W/bags.txt"

  {
    echo "sessao:      $NOME"
    echo "maquina:     $(hostname)"
    echo "inicio:      $(ts $INI) ($INI)"
    echo "fim:         $(ts $FIM) ($FIM)"
    echo "duracao_min: $(( (FIM - INI - 2 * MARGEM) / 60 ))"
    echo "origens:     ${origens:-nenhuma (janela manual)}"
    echo "bags:        ${bags:-nenhuma}"
    echo "registrado:  $(date '+%F %T')"
    if git -C "$WS" rev-parse >/dev/null 2>&1; then
      echo "ws_commit:   $(git -C "$WS" log -1 --format='%h %ci %s')"
      echo "ws_alterados_nao_commitados: $(git -C "$WS" status --short | wc -l)"
    fi
  } > "$W/info.txt"

  # Resumo.
  local warn err
  warn=$(grep -rhc '\[WARN' "$W/console" "$W/ros_log" 2>/dev/null | awk '{s+=$1} END{print s+0}')
  err=$(grep -rhcE '\[(ERROR|FATAL)\]' "$W/console" "$W/ros_log" 2>/dev/null | awk '{s+=$1} END{print s+0}')
  {
    echo "RESUMO $NOME  ($(ts $INI) -> $(ts $FIM))"
    echo "origens: ${origens:-nenhuma}"
    echo "bags:    ${bags:-nenhuma}"
    echo "total:   $warn avisos, $err erros, $usb desconexões USB"
    echo
    echo "== Avisos e erros por arquivo"
    printf '%-70s %6s %6s\n' ARQUIVO WARN ERROR
    find "$W/console" "$W/ros_log" -type f \( -name '*.log' -o -name '*.txt' \) | sort | while read -r f; do
      local w e
      w=$(grep -c '\[WARN' "$f"); e=$(grep -cE '\[(ERROR|FATAL)\]' "$f")
      [ $((w + e)) -gt 0 ] && printf '%-70s %6s %6s\n' "${f#"$W"/}" "$w" "$e"
    done
    echo
    echo "== Diagnóstico da ponte (MEGA_*/SERIAL_*)"
    grep -rhE '(MEGA|SERIAL)_[A-Z_]+:' "$W/ros_log" 2>/dev/null | grep -v MEGA_STATUS | sort | head -40 || true
    echo
    echo "== Erros mais comuns (horários e PIDs removidos)"
    grep -rhE '\[(ERROR|FATAL)\]' "$W/console" "$W/ros_log" 2>/dev/null \
      | sed -E 's/[0-9]{10}\.[0-9]+//g; s/(pid|PID) ?\[?[0-9]+\]?/pid N/g; s/-[0-9]+\]/]/g' \
      | sort | uniq -c | sort -rn | head -20
    echo
    echo "== Avisos mais comuns"
    grep -rhE '\[WARN' "$W/console" "$W/ros_log" 2>/dev/null \
      | sed -E 's/[0-9]{10}\.[0-9]+//g; s/-[0-9]+\]/]/g; s/[0-9]+\.[0-9]+ s/N s/g' \
      | sort | uniq -c | sort -rn | head -20
    echo
    echo "== Processos que morreram"
    grep -rh 'process has died' "$W/console" "$W/ros_log" 2>/dev/null | sed -E 's/, cmd .*//' | sort -u
    echo
    echo "== Eventos USB do kernel"
    if [ -s "$W/sistema/usb.log" ]; then cat "$W/sistema/usb.log"; else echo "(nenhum)"; fi
  } > "$W/resumo.txt"

  tar czf "$RAIZ/pacotes/$NOME.tar.gz" -C "$TMP" "$NOME" || { rm -rf "$TMP"; erro "falha no pacote"; }
  mv "$W" "$D"; rm -rf "$TMP"
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$(ts $INI)" "$(ts $FIM)" "$NOME" "$DEST" \
    "${origens% }" "$warn" "$err" "$usb" "${bags% }" >> "$RAIZ/indice.tsv"
  echo "    $n logs de nós, $warn avisos, $err erros, $usb desconexões USB; bags: ${bags:-nenhuma}"
  echo "    pasta: $D"
}

nome_sessao() {  # ini itens
  local primeiro=${2%%|*}; primeiro=$(basename "${primeiro:-manual}")
  local extra=$(( $(tr -cd '|' <<< "$2" | wc -c) ))
  local n="$(date -d @"$1" +%F_%H%M%S)_${primeiro%.txt}"
  [ "$extra" -gt 0 ] && n+="+${extra}"
  echo "$n"
}

# ---- subcomandos -----------------------------------------------------------------------------
cmd_missao() {
  local DESDE="" ATE="" NOME=""
  while [ $# -gt 0 ]; do
    case "$1" in
      --desde) DESDE=$2; shift 2 ;; --ate) ATE=$2; shift 2 ;; --nome) NOME=$2; shift 2 ;;
      *) erro "opção desconhecida: $1" ;;
    esac
  done
  if [ -n "$DESDE" ]; then
    local i f; i=$(date -d "$DESDE" +%s) || erro "data inválida"; f=$(date -d "${ATE:-now}" +%s) || erro "data inválida"
    local itens; itens=$(listar_itens "$i" "$f" | awk -v i="$i" '$2 >= i {print $3}' | paste -sd'|')
    registrar "$i" "$f" "$itens" missoes "${NOME:-$(nome_sessao "$i" "$itens")}"
  else
    # Sessão mais recente: o último grupo de itens de ~/logs desde hoje 00:00 (ou DATA_INICIO).
    local hoje; hoje=$(date -d "$(date +%F)" +%s)
    local g; g=$(listar_itens "$hoje" "$(date +%s)" | agrupar | tail -1)
    [ -n "$g" ] || erro "nenhum log em $LOGS criado hoje; use --desde/--ate"
    read -r i f itens <<< "$g"
    registrar "$i" "$f" "$itens" missoes "${NOME:-$(nome_sessao "$i" "$itens")}"
  fi
}

registrar_periodo() {  # inicio_epoch fim_epoch destino
  local agora; agora=$(date +%s)
  listar_itens "$1" "$2" | awk -v i="$1" -v f="$2" '$1 >= i && $1 < f' | agrupar | while read -r i f itens; do
    if [ "$f" -gt $((agora - 300)) ]; then
      echo ">>> $(nome_sessao "$i" "$itens"): ainda aberta (escrita há menos de 5 min), pulada"
      continue
    fi
    registrar "$i" "$f" "$itens" "$3" "$(nome_sessao "$i" "$itens")"
  done
}

cmd_historico() {
  local i0 f0; i0=$(date -d "$DATA_INICIO" +%s); f0=$(date -d "$(date +%F)" +%s)
  echo ">>> Histórico: sessões iniciadas de $(ts $i0) até $(ts $f0)"
  registrar_periodo "$i0" "$f0" historico
}

cmd_hoje() {
  local i0; i0=$(date -d "$(date +%F)" +%s)
  echo ">>> Hoje: sessões iniciadas desde $(ts $i0)"
  registrar_periodo "$i0" "$(date +%s)" missoes
}

cmd_status() {
  echo "== $RAIZ"
  du -sh "$RAIZ"/missoes "$RAIZ"/historico "$RAIZ"/pacotes 2>/dev/null
  echo "sessões: $(($(wc -l < "$RAIZ/indice.tsv") - 1))"
  echo
  echo "== Últimas sessões"
  { head -1 "$RAIZ/indice.tsv"; tail -n +2 "$RAIZ/indice.tsv" | tail -15; } | cut -f1-3,6-8 | column -t -s $'\t'
  echo
  echo "== Bags deste robô (desde $DATA_INICIO)"
  find "$BAGS" -mindepth 1 -maxdepth 1 -newermt "$DATA_INICIO" -printf '%f\n' 2>/dev/null | sort | while read -r b; do
    printf '  %-70s %s\n' "$b" "$(du -sh "$BAGS/$b" | cut -f1)"
  done
  echo
  df -h ~ | tail -1 | awk '{print "== Disco: " $4 " livres de " $2 " (" $5 " usado)"}'
}

cmd_limpar() {
  local APLICAR=0; [ "${1:-}" = "--aplicar" ] && APLICAR=1
  echo "== Retenção em $RAIZ (só aqui dentro)"
  echo "   Pastas abertas com mais de $RET_PASTA_DIAS dias são removidas; o .tar.gz em pacotes/ fica."
  local d nome alvo=0
  for d in "$RAIZ"/missoes/*/ "$RAIZ"/historico/*/; do
    [ -d "$d" ] || continue
    nome=$(basename "$d")
    [ -n "$(find "$d" -maxdepth 0 -mtime +"$RET_PASTA_DIAS")" ] || continue
    [ -f "$d/MANTER" ] && { echo "   mantida (MANTER): $nome"; continue; }
    if ! tar tzf "$RAIZ/pacotes/$nome.tar.gz" >/dev/null 2>&1; then
      echo "   PULADA (pacote ausente ou corrompido): $nome"; continue
    fi
    alvo=$((alvo + 1))
    if [ "$APLICAR" = 1 ]; then rm -rf "$d" && echo "   removida: $nome"; else echo "   removeria: $nome ($(du -sh "$d" | cut -f1))"; fi
  done
  [ "$alvo" = 0 ] && echo "   nada a remover"
  [ "$APLICAR" = 0 ] && [ "$alvo" -gt 0 ] && echo "   (simulação; rode com --aplicar para remover)"
  echo
  echo "   Para abrir de novo uma pasta removida: tar xzf $RAIZ/pacotes/<sessao>.tar.gz -C $RAIZ/historico"
  echo "   Para nunca remover uma sessão: touch $RAIZ/<missoes|historico>/<sessao>/MANTER"
  echo "   Bags em $BAGS NÃO são tocadas por este script."
}

case "${1:-}" in
  missao)    shift; cmd_missao "$@" ;;
  historico) shift; cmd_historico ;;
  hoje)      shift; cmd_hoje ;;
  status)    cmd_status ;;
  limpar)    shift; cmd_limpar "$@" ;;
  *) sed -n '2,16p' "$0"; exit 1 ;;
esac
