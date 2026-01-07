#!/usr/bin/env bash
set -euo pipefail

# ====== 固定你的工程路径（按你给的）======
WS="/home/lucas/jjl/ekf_rio_tc"
PKG="ekf_rio_tc"
LAUNCH_NAME="ColoRadar.launch"

# 默认 bag 根目录（按你给的）
DEFAULT_BAG_DIR="/home/lucas/jjl/ekf_rio_tc/src/EKF-RIO-TC/ekf_rio_tc/datasets/coloradar"

# 默认参数
SEQUENCE="aspen_run9"
BAG_PATH=""       # 若为空则用 DEFAULT_BAG_DIR/$SEQUENCE.bag
RATE="1.0"        # rosbag -r
START="0"         # rosbag -s (sec)
DURATION="0"      # rosbag -u (0=不限制)
ENABLE_RVIZ="True"
USE_SIM_TIME="True"

usage() {
  cat <<EOF
Usage:
  $(basename "$0") [options]

Options:
  -s <sequence>     Sequence name (default: $SEQUENCE)
  -b <bag_path>     Absolute bag path (default: $DEFAULT_BAG_DIR/<sequence>.bag)
  -r <rate>         Playback rate (default: $RATE)
  -t <start_sec>    Start time seconds, rosbag -s (default: $START)
  -d <duration_sec> Duration seconds, rosbag -u (default: $DURATION, 0=unlimited)
  --no-rviz         Disable RViz
  --rviz            Enable RViz (default)
  -h                Show help

Examples:
  $0
  $0 -s aspen_run3 -r 2 -t 10 -d 30
  $0 -b /data/aspen_run9.bag --no-rviz
EOF
}

# ====== 解析参数 ======
while [[ $# -gt 0 ]]; do
  case "$1" in
    -s) SEQUENCE="$2"; shift 2 ;;
    -b) BAG_PATH="$2"; shift 2 ;;
    -r) RATE="$2"; shift 2 ;;
    -t) START="$2"; shift 2 ;;
    -d) DURATION="$2"; shift 2 ;;
    --no-rviz) ENABLE_RVIZ="False"; shift ;;
    --rviz) ENABLE_RVIZ="True"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[ERR] Unknown arg: $1"; usage; exit 1 ;;
  esac
done

# ====== source workspace ======
if [[ ! -f "$WS/devel/setup.bash" ]]; then
  echo "[ERR] Cannot find $WS/devel/setup.bash (did you build catkin_ws?)"
  exit 1
fi
source "$WS/devel/setup.bash"

# ====== bag path ======
if [[ -z "$BAG_PATH" ]]; then
  BAG_PATH="$DEFAULT_BAG_DIR/${SEQUENCE}.bag"
fi
if [[ ! -f "$BAG_PATH" ]]; then
  echo "[ERR] Bag not found: $BAG_PATH"
  exit 1
fi

echo "[INFO] WS          : $WS"
echo "[INFO] Launch      : $PKG $LAUNCH_NAME"
echo "[INFO] Sequence    : $SEQUENCE"
echo "[INFO] Bag         : $BAG_PATH"
echo "[INFO] rate/start/u: $RATE / $START / $DURATION"
echo "[INFO] RViz        : $ENABLE_RVIZ"
echo "[INFO] use_sim_time: $USE_SIM_TIME"

# ====== 启动 roscore（若未启动）======
if ! rostopic list >/dev/null 2>&1; then
  echo "[INFO] roscore not running, starting roscore..."
  gnome-terminal -- bash -c "source '$WS/devel/setup.bash'; roscore; exec bash"
  sleep 2
fi

# ====== 启动 launch ======
gnome-terminal -- bash -c "
source '$WS/devel/setup.bash';
roslaunch $PKG $LAUNCH_NAME enable_rviz:=$ENABLE_RVIZ use_sim_time:=$USE_SIM_TIME;
exec bash"

sleep 2

# ====== 播放 bag ======
PLAY_CMD="rosbag play '$BAG_PATH' --clock -r $RATE -s $START"
if [[ "$DURATION" != "0" ]]; then
  PLAY_CMD="$PLAY_CMD -u $DURATION"
fi

gnome-terminal -- bash -c "
source '$WS/devel/setup.bash';
echo '[INFO] $PLAY_CMD';
$PLAY_CMD;
exec bash"
