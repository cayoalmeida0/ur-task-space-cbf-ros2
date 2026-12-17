#!/usr/bin/env bash
set -euo pipefail

# Posiciona Gazebo (metade esquerda) e RViz (metade direita) lado a lado
# em uma sessao X11 usando wmctrl ou xdotool (opt-in, sem alterar make sim).

TIMEOUT_S=20
GAZEBO_PATTERN="${GAZEBO_WINDOW_PATTERN:-Gazebo Sim}"
RVIZ_PATTERN="${RVIZ_WINDOW_PATTERN:-RViz}"
SCREEN_WIDTH_OVERRIDE="${SCREEN_WIDTH:-}"
SCREEN_HEIGHT_OVERRIDE="${SCREEN_HEIGHT:-}"
TOP_OFFSET="${TILE_TOP_OFFSET:-32}"
DRY_RUN=0

usage() {
  cat <<'EOF'
Uso: ./scripts/tile_sim_windows.sh [opcoes]

Posiciona as janelas do Gazebo (metade esquerda) e do RViz (metade direita)
lado a lado na tela X11. Requer wmctrl (recomendado) ou xdotool no host.

Opcoes:
  --timeout SEGUNDOS   Tempo maximo de espera pelas janelas (padrao: 20)
  --width PX           Largura total da tela (padrao: detectada ou 1920)
  --height PX          Altura util da tela (padrao: detectada ou 1048)
  --top-offset PX      Margem superior para barra do desktop (padrao: 32)
  --dry-run            Mostra a geometria calculada sem mover janelas
  -h, --help           Exibe esta ajuda
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --timeout)
      TIMEOUT_S="${2:?informe os segundos para --timeout}"
      shift 2
      ;;
    --width)
      SCREEN_WIDTH_OVERRIDE="${2:?informe a largura para --width}"
      shift 2
      ;;
    --height)
      SCREEN_HEIGHT_OVERRIDE="${2:?informe a altura para --height}"
      shift 2
      ;;
    --top-offset)
      TOP_OFFSET="${2:?informe a margem para --top-offset}"
      shift 2
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERRO: opcao desconhecida: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

detect_screen_size() {
  local w="" h=""
  if [[ -n "${SCREEN_WIDTH_OVERRIDE}" && -n "${SCREEN_HEIGHT_OVERRIDE}" ]]; then
    echo "${SCREEN_WIDTH_OVERRIDE} ${SCREEN_HEIGHT_OVERRIDE}"
    return
  fi
  if command -v xrandr >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
    read -r w h < <(
      xrandr --current 2>/dev/null \
        | awk '/\*/ {split($1, a, "x"); print a[1], a[2]; exit}' || true
    )
  fi
  if [[ -z "${w}" || -z "${h}" ]] && command -v xdpyinfo >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
    read -r w h < <(
      xdpyinfo 2>/dev/null \
        | awk '/dimensions:/ {split($2, a, "x"); print a[1], a[2]; exit}' || true
    )
  fi
  w="${SCREEN_WIDTH_OVERRIDE:-${w:-1920}}"
  h="${SCREEN_HEIGHT_OVERRIDE:-${h:-1080}}"
  echo "${w} ${h}"
}

read -r SCREEN_W SCREEN_H < <(detect_screen_size)
HALF_W=$(( SCREEN_W / 2 ))
USABLE_H=$(( SCREEN_H - TOP_OFFSET ))
if (( USABLE_H < 200 )); then
  USABLE_H="${SCREEN_H}"
  TOP_OFFSET=0
fi

if (( DRY_RUN == 1 )); then
  echo "Tela=${SCREEN_W}x${SCREEN_H} | Gazebo=0,${TOP_OFFSET},${HALF_W}x${USABLE_H} | RViz=${HALF_W},${TOP_OFFSET},${HALF_W}x${USABLE_H}"
  exit 0
fi

if [[ -z "${DISPLAY:-}" ]]; then
  echo "ERRO: DISPLAY nao definido. Execute este script no terminal grafico do host." >&2
  exit 1
fi

BACKEND=""
if command -v wmctrl >/dev/null 2>&1; then
  BACKEND="wmctrl"
elif command -v xdotool >/dev/null 2>&1; then
  BACKEND="xdotool"
else
  cat >&2 <<'EOF'
ERRO: nem wmctrl nem xdotool encontrados no host.
Instale um deles para posicionar automaticamente:
  sudo apt install wmctrl
Alternativa manual no GNOME/Ubuntu: selecione Gazebo e pressione Super+Seta Esquerda;
selecione RViz e pressione Super+Seta Direita.
EOF
  exit 1
fi

find_window_id() {
  local pattern="$1"
  if [[ "${BACKEND}" == "wmctrl" ]]; then
    wmctrl -l | awk -v pat="${pattern}" 'BEGIN{IGNORECASE=1} $0 ~ pat {print $1; exit}'
  else
    xdotool search --name "${pattern}" 2>/dev/null | head -n 1 || true
  fi
}

move_window() {
  local wid="$1" x="$2" y="$3" w="$4" h="$5"
  if [[ "${BACKEND}" == "wmctrl" ]]; then
    wmctrl -i -r "${wid}" -b remove,maximized_vert,maximized_horz || true
    wmctrl -i -r "${wid}" -e "0,${x},${y},${w},${h}"
  else
    xdotool windowmove "${wid}" "${x}" "${y}"
    xdotool windowsize "${wid}" "${w}" "${h}"
  fi
}

deadline=$(( $(date +%s) + TIMEOUT_S ))
gz_wid=""
rviz_wid=""
while (( $(date +%s) <= deadline )); do
  [[ -n "${gz_wid}" ]] || gz_wid="$(find_window_id "${GAZEBO_PATTERN}")"
  [[ -n "${rviz_wid}" ]] || rviz_wid="$(find_window_id "${RVIZ_PATTERN}")"
  if [[ -n "${gz_wid}" && -n "${rviz_wid}" ]]; then
    break
  fi
  sleep 0.5
done

if [[ -z "${gz_wid}" ]]; then
  echo "AVISO: janela do Gazebo ('${GAZEBO_PATTERN}') nao encontrada em ${TIMEOUT_S}s." >&2
else
  move_window "${gz_wid}" 0 "${TOP_OFFSET}" "${HALF_W}" "${USABLE_H}"
  echo "Gazebo posicionado a esquerda (0,${TOP_OFFSET},${HALF_W}x${USABLE_H})."
fi

if [[ -z "${rviz_wid}" ]]; then
  echo "AVISO: janela do RViz ('${RVIZ_PATTERN}') nao encontrada em ${TIMEOUT_S}s." >&2
else
  move_window "${rviz_wid}" "${HALF_W}" "${TOP_OFFSET}" "${HALF_W}" "${USABLE_H}"
  echo "RViz posicionado a direita (${HALF_W},${TOP_OFFSET},${HALF_W}x${USABLE_H})."
fi

if [[ -z "${gz_wid}" || -z "${rviz_wid}" ]]; then
  exit 1
fi
