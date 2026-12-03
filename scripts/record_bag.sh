#!/usr/bin/env bash
# record_bag.sh — grava rosbag2 do Scout Mini de forma segura (rodar DENTRO do container ROS 2).
#
# Uso:
#   ./record_bag.sh                 # checa tudo e grava
#   ./record_bag.sh -n volta1       # -n = nome: vira rosbag2_<data>_volta1 (só identifica a bag)
#   ./record_bag.sh --check         # só faz o preflight, não grava
#   ./record_bag.sh --force         # grava mesmo com tópico obrigatório faltando (NÃO recomendado)
#   Parar: Ctrl-C (fecha a bag corretamente e roda a verificação final).
#
# Edite SOMENTE o bloco CONFIG abaixo.
set -uo pipefail
HERE="$(dirname "$(readlink -f "$0")")"     # pasta deste script; os auxiliares ficam em $HERE/bags

############################## CONFIG ##############################
# Host: ~/Git/ros2_devcontainer_docker_compose/local_mount/bags  |  Container: ~/ros2_ws/bags (mesma pasta)
HOST_BAGS="$HOME/Git/ros2_devcontainer_docker_compose/local_mount/bags"
if [[ -d $HOME/ros2_ws ]]; then DEFAULT_OUT="$HOME/ros2_ws/bags"; else DEFAULT_OUT="$HOST_BAGS"; fi
OUT_DIR="${OUT_DIR:-$DEFAULT_OUT}"
MIN_FREE_GB=100           # aborta se tiver menos que isso livre (/Laser_map pesa ~2,7 GB/min)
SPLIT_BYTES=$((2 * 1024 * 1024 * 1024))      # quebra a bag em arquivos .mcap de 2 GB

# --- OBRIGATÓRIOS: se algum não estiver publicando, o script não grava ---
REQUIRED=(
  /livox/lidar                                  # LiDAR 1 = Livox MID360
  /livox/imu                                    # IMU do Livox (necessário p/ reprocessar FAST-LIO)
  /rslidar_imu_data                             # IMU do RoboSense E1 (imu_port 6688 no rslidar_sdk)
  /odom                                         # odometria de roda
  /scout/rc                                     # controle de rádio: sticks e chaves (sensor_msgs/Joy)
  /bievr_lio/odom                               # odometria do BIEVR-LIO (nav_msgs/Odometry, odom -> imu)
  /robot1/D455_1/color/image_raw/compressed     # RealSense D455 cor
  /tf
  /tf_static
  /robot_description                            # URDF (latched: publicado 1x)
)

# --- LiDAR 2 = RoboSense. Default do rslidar_sdk; se o seu for outro: LIDAR2_TOPIC=/xxx ./record_bag.sh ---
LIDAR2_TOPIC="${LIDAR2_TOPIC:-/rslidar_points}"

# --- Câmera IP: tópico de ENTRADA (full rate); o script gera uma versão a 1 Hz e grava só ela. ---
IPCAM_TOPIC="${IPCAM_TOPIC:-/axis/image_raw/compressed}"   # Axis (antes: /image_raw/compressed)
IPCAM_HZ=1.0
IPCAM_OUT="/axis/image_1hz/compressed"   # antes: /ipcam_1hz

# --- OPCIONAIS: só avisa se faltar ---
OPTIONAL=(
  /robot1/D455_1/color/camera_info
  /livox/points                                 # cópia PointCloud2 do Livox, p/ visualizar (Lichtblick/RViz); ~ dobra o custo do Livox
  /axis/ptz                                     # posição real do PTZ da Axis (pan/tilt rad, zoom)
  /axis/camera_info                             # calibração aproximada da Axis (p/ projetar no 3D)
  /cmd_vel
  /path
  /Odometry                                     # FAST-LIO (só se estiver rodando)
  /bievr_lio/bias/acc
  /bievr_lio/bias/gyro
  /imu/data
  /Laser_map      # mapa acumulado do FAST-LIO: ~77 MB/msg a 1 Hz (~58 GB em 22 min). Mantido a pedido.
)
#####################################################################

CHECK_ONLY=0; FORCE=0; LABEL=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) CHECK_ONLY=1;; --force) FORCE=1;;
    -n) LABEL="_$2"; shift;;
    -h|--help) sed -n 2,12p "$0"; exit 0;;
    *) echo "argumento desconhecido: $1"; exit 2;;
  esac; shift
done

red(){ printf '\033[31m%s\033[0m\n' "$*"; }; grn(){ printf '\033[32m%s\033[0m\n' "$*"; }; ylw(){ printf '\033[33m%s\033[0m\n' "$*"; }

# --- ambiente ROS ---
# (setup.bash do ROS usa variáveis não definidas: não pode rodar com `set -u`)
set +u
if ! command -v ros2 >/dev/null; then
  for f in /opt/ros/*/setup.bash; do [[ -f $f ]] && source "$f"; done
fi
[[ -f $HOME/ros2_ws/install/setup.bash ]] && source "$HOME/ros2_ws/install/setup.bash"
set -u
command -v ros2 >/dev/null || { red "ros2 não encontrado — rode dentro do container (docker exec -it ros2_dev_jazzy bash)."; exit 1; }

ERR=0
fail(){ red "✗ $*"; ERR=1; }

# --- espaço em disco ---
mkdir -p "$OUT_DIR" || { red "não consegui criar $OUT_DIR"; exit 1; }
FREE_GB=$(df -BG --output=avail "$OUT_DIR" | tail -1 | tr -dc 0-9)
(( FREE_GB >= MIN_FREE_GB )) && grn "✓ disco livre: ${FREE_GB} GB" || fail "só ${FREE_GB} GB livres (mínimo ${MIN_FREE_GB})"

# --- config de entrada obrigatória ---
[[ -z $LIDAR2_TOPIC ]] && fail "LIDAR2_TOPIC vazio (edite o script ou: LIDAR2_TOPIC=/seu/topico $0)"
[[ -z $IPCAM_TOPIC  ]] && fail "IPCAM_TOPIC vazio (edite o script ou: IPCAM_TOPIC=/seu/topico $0)"

# --- tópicos + TF: um nó só checa tudo em paralelo (~5 s), em vez de um `ros2 topic echo` por tópico ---
LATCHED=(/tf_static /robot_description)   # publicados 1x (transient_local): pede a mensagem guardada
PF_REQ=("${REQUIRED[@]}")
[[ -n $LIDAR2_TOPIC ]] && PF_REQ+=("$LIDAR2_TOPIC")
[[ -n $IPCAM_TOPIC  ]] && PF_REQ+=("$IPCAM_TOPIC")
echo "== Preflight (tópicos e TF em paralelo, ~5 s) =="
TOPICS_FILE=$(mktemp)
python3 "$HERE/bags/preflight.py" --required "${PF_REQ[@]}" --optional "${OPTIONAL[@]}" \
  --latched "${LATCHED[@]}" --topics-out "$TOPICS_FILE"
PF_RC=$?
TOPIC_LIST=$(cat "$TOPICS_FILE"); rm -f "$TOPICS_FILE"
(( PF_RC == 130 )) && { red "Interrompido — nada foi gravado."; exit 130; }
(( PF_RC )) && ERR=1
[[ -z $TOPIC_LIST ]] && { red "nenhum tópico visto: nós não estão rodando (ou ROS_DOMAIN_ID/RMW diferente)."; exit 1; }
has_topic(){ grep -q "^$1 " <<<"$TOPIC_LIST"; }   # TOPIC_LIST: uma linha "nome tipo" por tópico

# --- "esqueci alguma coisa?": sensores ativos que NÃO estão na lista ---
echo "== Tópicos de sensor ativos que não serão gravados =="
KNOWN=" ${REQUIRED[*]} $LIDAR2_TOPIC $IPCAM_TOPIC ${OPTIONAL[*]} "
while read -r name type; do
  case "$type" in
    sensor_msgs/msg/PointCloud2|sensor_msgs/msg/LaserScan|sensor_msgs/msg/Imu|sensor_msgs/msg/Image|\
sensor_msgs/msg/CompressedImage|sensor_msgs/msg/NavSatFix|sensor_msgs/msg/Joy|sensor_msgs/msg/JointState|nav_msgs/msg/Odometry|\
livox_ros_driver2/msg/CustomMsg|geometry_msgs/msg/Vector3)
      [[ $KNOWN == *" $name "* ]] || echo "  ? $name  [$type]";;
  esac
done <<<"$TOPIC_LIST"

if (( ERR )) && (( ! FORCE )); then red "Preflight FALHOU — nada foi gravado. (--force ignora)"; exit 1; fi
(( CHECK_ONLY )) && { grn "Preflight OK (--check)."; exit 0; }

# --- throttle da câmera IP a 1 Hz ---
PIDS=()
# para um processo: manda o sinal, espera até 5 s e então SIGKILL (o script nunca trava esperando)
stop_pid(){ local p=$1 sig=$2 i; kill -"$sig" "$p" 2>/dev/null || return 0
  for i in {1..50}; do kill -0 "$p" 2>/dev/null || { wait "$p" 2>/dev/null; return 0; }; sleep 0.1; done
  kill -KILL "$p" 2>/dev/null; wait "$p" 2>/dev/null; return 0; }
cleanup(){ local p; for p in "${PIDS[@]:-}"; do [[ -n $p ]] && stop_pid "$p" TERM; done; PIDS=(); }
trap cleanup EXIT     # qualquer saída do script (erro, Ctrl-C) encerra o throttle
# Ctrl-C antes de a gravação começar: encerra o throttle (ele roda em outra sessão e não recebe o Ctrl-C)
trap 'echo; cleanup; red "Interrompido antes de gravar — nada foi gravado."; exit 130' INT TERM
ipcam_args=()
if [[ -n $IPCAM_TOPIC ]]; then
  # setsid: sessão própria, o Ctrl-C do terminal não chega nele (quem encerra é o cleanup, com SIGTERM).
  # Não usar `set -m` aqui: ele troca o dono do terminal no meio do script e quebrava sleep/Ctrl-C.
  setsid python3 "$HERE/bags/ipcam_throttle.py" "$IPCAM_TOPIC" "$IPCAM_HZ" "$IPCAM_OUT" >/tmp/ipcam_throttle.log 2>&1 </dev/null &
  THR_PID=$!
  PIDS+=("$THR_PID")
  # espera o throttle publicar a 1ª mensagem (até 10 s pelo relógio), em vez de um sleep fixo + echo
  THR_END=$((SECONDS + 10))
  while (( SECONDS < THR_END )); do
    grep -q "primeira mensagem" /tmp/ipcam_throttle.log 2>/dev/null && break
    kill -0 "$THR_PID" 2>/dev/null || break
    sleep 0.1
  done
  if ! grep -q "primeira mensagem" /tmp/ipcam_throttle.log 2>/dev/null; then
    cleanup; fail "throttle da câmera IP não produziu $IPCAM_OUT (log: /tmp/ipcam_throttle.log)"
    tail -5 /tmp/ipcam_throttle.log 2>/dev/null | sed 's/^/     /'
    (( FORCE )) || exit 1
  fi
  ipcam_args=("$IPCAM_OUT")
fi

# --- monta lista final (só o que existe) ---
REC=("${REQUIRED[@]}" "${ipcam_args[@]}")
[[ -n $LIDAR2_TOPIC ]] && REC+=("$LIDAR2_TOPIC")
for t in "${OPTIONAL[@]}"; do has_topic "$t" && REC+=("$t"); done

BAG="$OUT_DIR/rosbag2_$(date +%Y_%m_%d-%H_%M_%S)${LABEL}"
echo "== Gravando em $BAG =="; printf '   %s\n' "${REC[@]}"
echo "   (Ctrl-C para parar)"

REC_LOG=/tmp/record_bag_ros2.log

# monitor ao vivo (tamanho, MB/s e Hz por tópico) em background; MONITOR=0 desliga
MON_PID=""
if [[ ${MONITOR:-1} == 1 ]]; then
  OPT=(); for t in "${REC[@]}"; do [[ " ${OPTIONAL[*]} " == *" $t "* ]] && OPT+=("$t"); done
  REQ=(); for t in "${REC[@]}"; do [[ " ${OPTIONAL[*]} " == *" $t "* ]] || REQ+=("$t"); done
  python3 "$HERE/bags/bag_monitor.py" "$BAG" --required "${REQ[@]}" --optional "${OPT[@]}" </dev/null &
  MON_PID=$!
fi

# O gravador roda em PRIMEIRO PLANO: o Ctrl-C do teclado chega direto nele, e ele não pode ser
# suspenso pelo terminal nem herdar SIGINT ignorado (os dois problemas de rodá-lo com `&`).
# O trap só impede que o script morra junto, para fazer a verificação final.
trap 'echo; ylw "Parando... aguarde a bag ser fechada."' INT TERM
ros2 bag record -o "$BAG" -s mcap --max-bag-size "$SPLIT_BYTES" --disable-keyboard-controls \
  --topics "${REC[@]}" >"$REC_LOG" 2>&1
REC_RC=$?
if [[ ! -d $BAG ]] && (( REC_RC == 130 )); then   # Ctrl-C antes de o gravador terminar de iniciar
  [[ -n $MON_PID ]] && stop_pid "$MON_PID" TERM
  ylw "Interrompido antes de o gravador começar — nada foi gravado."; exit 130
fi
# daqui até o fim, Ctrl-C extra não interrompe a limpeza nem a verificação final
trap 'echo; ylw "Aguarde: encerrando e verificando a bag..."' INT TERM
[[ -n $MON_PID ]] && stop_pid "$MON_PID" TERM
cleanup
if grep -qE "\[(ERROR|FATAL)\]" "$REC_LOG"; then red "erros do gravador ($REC_LOG):"; grep -E "\[(ERROR|FATAL)\]" "$REC_LOG" | tail -5; fi

# --- verificação final ---
echo "== Resultado =="
[[ -f $BAG/metadata.yaml ]] || { red "✗ BAG NÃO FOI SALVA CORRETAMENTE: sem $BAG/metadata.yaml (código $REC_RC)"; tail -15 "$REC_LOG"; exit 1; }
ros2 bag info "$BAG" | grep -E "Duration|Messages|Size|Topic:" | sed 's/Serialization Format.*//'
echo "$BAG"
ls -lh "$BAG"
