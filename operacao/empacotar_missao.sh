#!/usr/bin/env bash
# EMPACOTAR_MISSAO v1 (27/11/2026): junta tudo de uma missão num pacote pronto para o lnav.
#
# Não mexe em nada: só lê ~/logs, ~/.ros/log e o journal, e grava em ~/logs_pacotes/.
#
# Uso:
#   ~/empacotar_missao.sh                          # pasta mais recente de ~/logs
#   ~/empacotar_missao.sh 17-11_135419             # uma pasta de ~/logs (nome ou caminho)
#   ~/empacotar_missao.sh --desde "2026-11-17 13:50" --ate "2026-11-17 19:00" [nome]
#
# Pacote: ~/logs_pacotes/<nome>.tar.gz com
#   console/   saída dos launches (cópia da pasta de ~/logs, se houver)
#   ros_log/   logs dos nós (~/.ros/log/<nó>_<pid>_<ms>.log) e pastas de launch da janela
#   sistema/   kernel.log, usb.log (conexões/quedas USB), portas serial
#   info.txt   máquina, janela de tempo, commit do workspace
#   resumo.txt avisos e erros por arquivo e mensagens mais comuns
set -uo pipefail

WS=~/robo_jazzy_ws
ROSLOG=${ROS_LOG_DIR:-${ROS_HOME:-~/.ros}/log}
SAIDA=~/logs_pacotes
MARGEM=60   # segundos extras antes e depois da janela

erro() { echo "!!! $*" >&2; exit 1; }

PASTA=""; DESDE=""; ATE=""; NOME=""
while [ $# -gt 0 ]; do
  case "$1" in
    --desde) DESDE=$2; shift 2 ;;
    --ate)   ATE=$2;   shift 2 ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) if [ -n "$DESDE" ]; then NOME=$1; else PASTA=$1; fi; shift ;;
  esac
done

# ---- janela de tempo -------------------------------------------------------
if [ -n "$DESDE" ]; then
  [ -n "$ATE" ] || ATE=$(date '+%F %T')
  INI=$(date -d "$DESDE" +%s) || erro "data inválida: $DESDE"
  FIM=$(date -d "$ATE" +%s)   || erro "data inválida: $ATE"
  [ -n "$NOME" ] || NOME=$(date -d @"$INI" +%F_%H%M%S)
else
  if [ -z "$PASTA" ]; then
    PASTA=$(ls -td ~/logs/*/ 2>/dev/null | head -1) || true
    [ -n "$PASTA" ] || erro "nenhuma pasta em ~/logs"
  elif [ ! -d "$PASTA" ]; then
    PASTA=~/logs/$PASTA
  fi
  [ -d "$PASTA" ] || erro "pasta não encontrada: $PASTA"
  PASTA=$(cd "$PASTA" && pwd)
  # início = criação da pasta (ou o arquivo mais antigo); fim = última escrita
  INI=$(stat -c %W "$PASTA")
  ANT=$(find "$PASTA" -type f -printf '%T@\n' | sort -n | head -1 | cut -d. -f1)
  if [ "${INI:-0}" -le 0 ] || { [ -n "$ANT" ] && [ "$ANT" -lt "$INI" ]; }; then INI=${ANT:-$(stat -c %Y "$PASTA")}; fi
  FIM=$(find "$PASTA" -type f -printf '%T@\n' | sort -n | tail -1 | cut -d. -f1)
  [ -n "$FIM" ] || FIM=$(stat -c %Y "$PASTA")
  NOME=$(date -d @"$INI" +%F_%H%M%S)_$(basename "$PASTA")
fi
[ "$FIM" -ge "$INI" ] || erro "fim antes do início"
INI=$((INI - MARGEM)); FIM=$((FIM + MARGEM))
I_TXT=$(date -d @"$INI" '+%F %T'); F_TXT=$(date -d @"$FIM" '+%F %T')

TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
D=$TMP/$NOME; mkdir -p "$D"/{console,ros_log,sistema}
echo ">>> Missão $NOME: $I_TXT -> $F_TXT"

# ---- saída dos launches ----------------------------------------------------
[ -n "$PASTA" ] && cp -a "$PASTA"/. "$D/console/" && echo "    console: $(find "$D/console" -type f | wc -l) arquivos"

# ---- logs do ROS da janela -------------------------------------------------
# Nós: <nó>_<pid>_<início em ms>.log; entra se começou antes do fim e escreveu depois do início.
n=0
while IFS= read -r -d '' f; do
  ms=${f##*_}; ms=${ms%.log}
  [[ $ms =~ ^[0-9]{13}$ ]] && [ $((ms / 1000)) -gt "$FIM" ] && continue
  cp -p "$f" "$D/ros_log/" && n=$((n + 1))
done < <(find "$ROSLOG" -maxdepth 1 -type f -name '*.log' -newermt "@$INI" -print0)
# Pastas de launch (AAAA-MM-DD-HH-MM-SS-...) iniciadas dentro da janela.
for p in "$ROSLOG"/20[0-9][0-9]-*/; do
  [ -d "$p" ] || continue
  t=$(basename "$p" | cut -d- -f1-6)
  s=$(date -d "${t:0:10} ${t:11:2}:${t:14:2}:${t:17:2}" +%s 2>/dev/null) || continue
  if [ "$s" -ge "$INI" ] && [ "$s" -le "$FIM" ]; then cp -a "$p" "$D/ros_log/" && n=$((n + 1)); fi
done
echo "    ros_log: $n itens"

# ---- sistema ---------------------------------------------------------------
journalctl -k --since "$I_TXT" --until "$F_TXT" -o short-iso-precise --no-pager > "$D/sistema/kernel.log" 2>&1 || true
grep -iE 'usb [0-9-]+(\.[0-9]+)*:|ch34|cp210|ftdi|ttyUSB|ttyACM|disconnect|over-current|reset' \
  "$D/sistema/kernel.log" > "$D/sistema/usb.log" || true
{ echo "# /dev/serial/by-path no momento do empacotamento"; ls -l /dev/serial/by-path/ 2>&1; } > "$D/sistema/portas_serial.txt"
echo "    kernel: $(wc -l < "$D/sistema/kernel.log") linhas, $(grep -ci disconnect "$D/sistema/usb.log") desconexões USB"

# ---- informações -----------------------------------------------------------
{
  echo "missao:      $NOME"
  echo "maquina:     $(hostname)"
  echo "inicio:      $I_TXT ($INI)"
  echo "fim:         $F_TXT ($FIM)"
  echo "duracao_min: $(( (FIM - INI - 2 * MARGEM) / 60 ))"
  echo "pasta_logs:  ${PASTA:-nenhuma}"
  echo "empacotado:  $(date '+%F %T')"
  if git -C "$WS" rev-parse >/dev/null 2>&1; then
    echo "ws_commit:   $(git -C "$WS" log -1 --format='%h %ci %s')"
    echo "ws_alterados_nao_commitados: $(git -C "$WS" status --short | wc -l)"
  fi
} > "$D/info.txt"
git -C "$WS" status --short > "$D/sistema/ws_git_status.txt" 2>/dev/null || true

# ---- resumo ----------------------------------------------------------------
{
  echo "RESUMO $NOME  ($I_TXT -> $F_TXT)"
  echo
  echo "== Avisos e erros por arquivo"
  printf '%-60s %6s %6s %6s\n' ARQUIVO WARN ERROR FATAL
  find "$D/console" "$D/ros_log" -type f -name '*.log' | sort | while read -r f; do
    w=$(grep -c '\[WARN' "$f"); e=$(grep -c '\[ERROR\]' "$f"); x=$(grep -c '\[FATAL\]' "$f")
    [ $((w + e + x)) -gt 0 ] && printf '%-60s %6s %6s %6s\n' "${f#"$D"/}" "$w" "$e" "$x"
  done
  echo
  echo "== Erros mais comuns (horários e PIDs removidos)"
  grep -rhE '\[(ERROR|FATAL)\]' "$D/console" "$D/ros_log" 2>/dev/null \
    | sed -E 's/[0-9]{10}\.[0-9]+//g; s/(pid|PID) ?\[?[0-9]+\]?/pid N/g; s/-[0-9]+\]/]/g' \
    | sort | uniq -c | sort -rn | head -20
  echo
  echo "== Avisos mais comuns"
  grep -rhE '\[WARN' "$D/console" "$D/ros_log" 2>/dev/null \
    | sed -E 's/[0-9]{10}\.[0-9]+//g; s/-[0-9]+\]/]/g; s/[0-9]+\.[0-9]+ s/N s/g' \
    | sort | uniq -c | sort -rn | head -20
  echo
  echo "== Processos que morreram"
  grep -rh 'process has died' "$D/console" "$D/ros_log" 2>/dev/null | sed -E 's/, cmd .*//' | sort -u
  echo
  echo "== Eventos USB do kernel"
  if [ -s "$D/sistema/usb.log" ]; then cat "$D/sistema/usb.log"; else echo "(nenhum)"; fi
} > "$D/resumo.txt"

# ---- pacote ----------------------------------------------------------------
mkdir -p "$SAIDA"
tar czf "$SAIDA/$NOME.tar.gz" -C "$TMP" "$NOME" || erro "falha ao criar o pacote"
echo ">>> Pacote: $SAIDA/$NOME.tar.gz ($(du -h "$SAIDA/$NOME.tar.gz" | cut -f1))"
echo "    Para puxar (no seu PC): rsync -a robo:logs_pacotes/$NOME.tar.gz ."
