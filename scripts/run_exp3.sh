#!/usr/bin/env bash

set -e
set -o pipefail

PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ "$#" -lt 4 ]; then
    echo "Usage:"
    echo "$0 DATASET_DIR DCGVINS_WS GVINS_N_WS OUTPUT_DIR [DURATION]"
    exit 1
fi

DATASET="$(realpath "$1")"
WS_M="$(realpath "$2")"
WS_N="$(realpath "$3")"
RUN="$(realpath -m "$4")"

DURATION="${5:-1600}"

[[ "$DURATION" =~ ^[0-9]+$ ]]
test "$DURATION" -ge 1
test "$DURATION" -le 1600

# Release candidate weighting gain.

GVINS="$WS_N/src/GVINS"

BAG_M="$DATASET/Algorithm_Input/Agent_M_runtime_1600s.bag"
BAG_N="$DATASET/Algorithm_Input/Agent_N_runtime_1600s.bag"

test -s "$BAG_M"
test -s "$BAG_N"
test -s "$DATASET/Algorithm_Input/playback_topics.txt"

test -x "$WS_M/devel/lib/gvins/gvins"
test -x "$WS_N/devel/lib/gvins/gvins"

if [ -e "$RUN" ]; then
    echo "STOP: Output directory already exists"
    exit 1
fi

unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH
unset LD_LIBRARY_PATH PKG_CONFIG_PATH

source /opt/ros/noetic/setup.bash
source "$WS_M/devel/setup.bash"

ACTUAL_PACKAGE="$(realpath "$(rospack find gvins)")"

test "$ACTUAL_PACKAGE" = "$PROJECT/estimator"

echo "DCGVINS_PACKAGE: $ACTUAL_PACKAGE"
echo "DATASET: $DATASET"
echo "RATIONAL_GAIN: 4.0 (compiled constant)"

START=1776397168.6

mkdir -p "$RUN/agent_m" \
         "$RUN/agent_n" \
         "$RUN/logs"

export RUN BAG_M BAG_N START DURATION

echo "===== 1. PREPARE DUAL GVINS CONFIG ====="


export PROJECT RUN

python3 - <<'PY_CONFIG'
import os
import re
from pathlib import Path

project = Path(os.environ["PROJECT"])
run = Path(os.environ["RUN"])

for agent in ["m", "n"]:

    src = project / "config/experiment3" / f"agent_{agent}.yaml"

    content = src.read_text()

    placeholder = f"/tmp/dcgvins_output/agent_{agent}"

    content = content.replace(
        placeholder,
        str(run / f"agent_{agent}")
    )

    # Explicitly set the output directory.
    content, count = re.subn(
        r'^output_dir\s*:.*$',
        lambda m: 'output_dir: "' +
                  str(run / f"agent_{agent}") +
                  '/"',
        content,
        flags=re.M
    )

    assert count == 1, f"Invalid output_dir: {src}"

    (run / f"agent_{agent}.yaml").write_text(content)

    print("CONFIG_READY:", agent)

PY_CONFIG

# ============================================================
# 2. Prepare namespaced Agent N playback data.
# Original bags remain unchanged.
# ============================================================


echo "===== 2. VERIFY RUNTIME INPUTS ====="

ls -lh "$BAG_M" "$BAG_N"

# ============================================================
# 3. GVINS position bridge
# ============================================================

echo "===== 3. CREATE GVINS POSITION BRIDGE ====="

cp "$PROJECT/estimator/scripts/gvins_peer_bridge.py" "$RUN/gvins_peer_bridge.py"

# ============================================================
# 4. RViz configuration
# ============================================================

cat > "$RUN/dual_gvins.rviz" <<'RVIZ'
Panels:
  - Class: rviz/Displays
    Name: Displays
  - Class: rviz/Views
    Name: Views
Visualization Manager:
  Class: ""
  Enabled: true
  Global Options:
    Fixed Frame: exp3_enu
    Background Color: 25; 25; 30
    Frame Rate: 30
  Displays:
    - Class: rviz/Grid
      Name: Grid
      Enabled: true
      Cell Size: 10
      Plane Cell Count: 100
      Alpha: 0.5
    - Class: rviz/Path
      Name: Agent N - Standalone GVINS
      Enabled: true
      Topic: /dual_visualization/agent_n
      Color: 0; 170; 255
      Alpha: 1
      Line Style: Billboards
      Line Width: 0.3
      Buffer Length: 1
    - Class: rviz/Path
      Name: Agent M - DC-GVINS
      Enabled: true
      Topic: /dual_visualization/agent_m
      Color: 0; 255; 80
      Alpha: 1
      Line Style: Billboards
      Line Width: 0.3
      Buffer Length: 1
  Tools:
    - Class: rviz/Interact
    - Class: rviz/MoveCamera
    - Class: rviz/Select
    - Class: rviz/FocusCamera
  Views:
    Current:
      Class: rviz/Orbit
      Distance: 150
      Pitch: 1.5
      Yaw: 0
      Focal Point:
        X: 0
        Y: 0
        Z: 0
      Target Frame: <Fixed Frame>
Window Geometry:
  Width: 1400
  Height: 900
RVIZ

# ============================================================
# 5. Start isolated ROS master
# ============================================================

export ROS_MASTER_URI=http://127.0.0.1:11335
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME

export ROS_HOME="$RUN/ros_home"
export ROS_LOG_DIR="$RUN/logs/ros"

mkdir -p "$ROS_HOME" "$ROS_LOG_DIR"

PIDS=()

cleanup() {

    echo "===== STOP DUAL GVINS ====="

    for ((i=${#PIDS[@]}-1; i>=0; i--)); do
        kill -INT "${PIDS[i]}" 2>/dev/null || true
    done

    sleep 3

    for PID in "${PIDS[@]}"; do
        kill -TERM "$PID" 2>/dev/null || true
    done

    for PID in "${PIDS[@]}"; do
        wait "$PID" 2>/dev/null || true
    done
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if timeout 3 rosnode list >/dev/null 2>&1; then
    echo "ROS_MASTER_ALREADY_EXISTS"
    exit 1
fi

echo "===== 4. START ROS MASTER ====="

roscore -p 11335 > "$RUN/logs/roscore.log" 2>&1 &
PIDS+=("$!")

for i in $(seq 1 20); do
    if timeout 2 rosnode list >/dev/null 2>&1; then
        break
    fi
    sleep 1
done

rosparam set /use_sim_time true
rosparam set /output_dir "$RUN/agent_m"
rosparam set /enable_weight_logging true

# ============================================================
# 6. Agent N standalone GVINS
# ============================================================

echo "===== 5. START AGENT N STANDALONE GVINS ====="

N_REMAPS=(
    /camera/color/image_raw:=/agent_n/camera/color/image_raw
    /mavros/imu/data_raw:=/agent_n/mavros/imu/data_raw
    /mavros/imu/data:=/agent_n/mavros/imu/data
    /ublox_driver/range_meas:=/agent_n/ublox_driver/range_meas
    /ublox_driver/ephem:=/agent_n/ublox_driver/ephem
    /ublox_driver/glo_ephem:=/agent_n/ublox_driver/glo_ephem
    /ublox_driver/iono_params:=/agent_n/ublox_driver/iono_params
    /ublox_driver/time_pulse_info:=/agent_n/ublox_driver/time_pulse_info
    /gvins_feature_tracker/feature:=/agent_n/gvins_feature_tracker/feature
    /gvins_feature_tracker/restart:=/agent_n/gvins_feature_tracker/restart
    /tf:=/agent_n/tf
    /tf_static:=/agent_n/tf_static
)

(
    source "$WS_N/devel/setup.bash"

    exec "$WS_N/devel/lib/gvins_feature_tracker/gvins_feature_tracker" \
        __ns:=/agent_n \
        __name:=gvins_feature_tracker \
        _config_file:="$RUN/agent_n.yaml" \
        _gvins_folder:="$GVINS/" \
        "${N_REMAPS[@]}"

) > "$RUN/logs/agent_n_tracker.log" 2>&1 &

PIDS+=("$!")

(
    source "$WS_N/devel/setup.bash"

    exec "$WS_N/devel/lib/gvins/gvins" \
        __ns:=/agent_n \
        __name:=gvins \
        _config_file:="$RUN/agent_n.yaml" \
        _gvins_folder:="$GVINS/" \
        "${N_REMAPS[@]}"

) > "$RUN/logs/agent_n_gvins.log" 2>&1 &

PIDS+=("$!")

# ============================================================
# 7. Agent M DC-GVINS
# ============================================================

echo "===== 6. START AGENT M DC-GVINS ====="

roslaunch gvins device2_dcgvins_0421.launch \
    config_path:="$RUN/agent_m.yaml" \
    gvins_path:="$PROJECT/" \
    > "$RUN/logs/agent_m.log" 2>&1 &

PIDS+=("$!")

python3 -u "$RUN/gvins_peer_bridge.py" \
    > "$RUN/logs/bridge.log" 2>&1 &

PIDS+=("$!")

if [ -n "${DISPLAY:-}" ]; then

    rviz -d "$RUN/dual_gvins.rviz" \
        > "$RUN/logs/rviz.log" 2>&1 &

    PIDS+=("$!")

else

    echo "WARNING: NO_DESKTOP_DISPLAY"

fi

sleep 8

check_node() {
    local RESULT
    RESULT=$(timeout 5 rosnode ping -c 1 "$1" 2>&1 || true)
    grep -q "xmlrpc reply" <<< "$RESULT"
}

echo "===== 7. CHECK ALL NODES ====="

for NODE in \
    /agent_n/gvins \
    /agent_n/gvins_feature_tracker \
    /gvins \
    /gvins_feature_tracker \
    /gvins_peer_bridge
do
    if ! check_node "$NODE"; then
        echo "NODE_FAILED: $NODE"
        tail -30 "$RUN/logs/agent_n_gvins.log"
        tail -30 "$RUN/logs/agent_m.log"
        tail -30 "$RUN/logs/bridge.log"
        exit 1
    fi

    echo "NODE_ALIVE: $NODE"
done

# ============================================================
# 8. Unified rosbag playback
# ============================================================

echo "===== VERIFY COOPERATIVE INITIALIZATION ====="

grep -q "Real-time DD processor initialized" \
    "$RUN/logs/agent_m.log"

grep -q "DD processor linked to estimator" \
    "$RUN/logs/agent_m.log"

echo "DD_PROCESSOR_INITIALIZATION_VERIFIED"

rosnode info /gvins > "$RUN/agent_m_startup_info.txt"

grep -q "/ublox_driver_secondary/ephem" \
    "$RUN/agent_m_startup_info.txt"

grep -q "/ublox_driver/ephem" \
    "$RUN/agent_m_startup_info.txt"

echo "COOPERATIVE_EPHEMERIS_SUBSCRIPTIONS_VERIFIED"

grep -q "/ublox_driver_secondary/receiver_pvt" \
    "$RUN/agent_m_startup_info.txt"

echo "COOPERATIVE_SUBSCRIPTIONS_VERIFIED"

echo "===== VERIFY ACTIVE EXECUTABLES ====="

M_PID=$(awk '/^Pid:/ {print $2}' \
    "$RUN/agent_m_startup_info.txt")

rosnode info /agent_n/gvins \
    > "$RUN/agent_n_startup_info.txt"

N_PID=$(awk '/^Pid:/ {print $2}' \
    "$RUN/agent_n_startup_info.txt")

test -n "$M_PID"
test -n "$N_PID"

M_EXE=$(readlink -f "/proc/$M_PID/exe")
N_EXE=$(readlink -f "/proc/$N_PID/exe")

test "$M_EXE" = \
    "$(realpath "$WS_M/devel/lib/gvins/gvins")"

test "$N_EXE" = \
    "$(realpath "$WS_N/devel/lib/gvins/gvins")"

echo "AGENT_M_EXECUTABLE: $M_EXE"
echo "AGENT_N_EXECUTABLE: $N_EXE"

echo "RELEASE_EXECUTABLES_VERIFIED"

echo "===== 8. START SYNCHRONIZED PLAYBACK ====="
echo "RUN_DIRECTORY: $RUN"

mapfile -t PLAY_TOPICS < "$DATASET/Algorithm_Input/playback_topics.txt"
test "${#PLAY_TOPICS[@]}" -eq 21

timeout -k 10s "$((DURATION + 120))s" rosbag play \
    "$BAG_M" \
    "$BAG_N" \
    --clock \
    -r 1.0 \
    -u "$DURATION" \
    --topics "${PLAY_TOPICS[@]}" \
    </dev/null > "$RUN/logs/playback.log" 2>&1 &

BAG_PID=$!
PIDS+=("$BAG_PID")

echo "===== VERIFY GNSS SUBSCRIPTIONS AFTER PLAYBACK ====="

RAW_SUBSCRIPTIONS_READY=0

for attempt in $(seq 1 60); do

    if ! kill -0 "$BAG_PID" 2>/dev/null; then
        echo "FAILED: Playback stopped before GNSS readiness"
        exit 1
    fi

    if timeout 3 rosnode info /gvins \
        > "$RUN/agent_m_playback_info.txt" 2>/dev/null
    then

        if grep -Eq \
            '^[[:space:]]*\* /ublox_driver/range_meas([[:space:]]|$)' \
            "$RUN/agent_m_playback_info.txt" \
        && grep -Eq \
            '^[[:space:]]*\* /ublox_driver_secondary/range_meas([[:space:]]|$)' \
            "$RUN/agent_m_playback_info.txt"
        then
            RAW_SUBSCRIPTIONS_READY=1
            break
        fi
    fi

    sleep 1

done

if [ "$RAW_SUBSCRIPTIONS_READY" -ne 1 ]; then

    echo "FAILED: GNSS raw subscriptions not registered"

    tail -60 "$RUN/logs/agent_m.log" || true

    exit 1
fi

echo "PRIMARY_GNSS_RAW_SUBSCRIPTION_VERIFIED"
echo "SECONDARY_GNSS_RAW_SUBSCRIPTION_VERIFIED"
echo "COOPERATIVE_RAW_SUBSCRIPTIONS_VERIFIED"


while kill -0 "$BAG_PID" 2>/dev/null; do

    for NODE in /agent_n/gvins /gvins /gvins_peer_bridge; do
        check_node "$NODE" || {
            echo "NODE_DIED: $NODE"
            exit 1
        }
    done

    echo
    echo "===== CURRENT PROGRESS ====="

    tail -c 1200 "$RUN/logs/playback.log" \
        | tr '\r' '\n' \
        | grep 'Duration:' | tail -1 || true

    wc -l \
        "$RUN/agent_n/gnss_result.csv" \
        "$RUN/agent_m/gnss_result.csv" \
        "$RUN/agent_m/gnss_dd_result.csv" \
        2>/dev/null || true

    grep 'PEER_SOURCE=' "$RUN/logs/bridge.log" \
        | tail -1 || true

    sleep 10

done

wait "$BAG_PID"

sleep 3

echo "===== 9. VERIFY PEER POSITION PUBLISHER ====="

rostopic info /ublox_driver_secondary/receiver_pvt

rostopic info /agent_n/gvins/gnss_fused_lla

rosnode info /gvins_peer_bridge \
    > "$RUN/bridge_node_info.txt"

rosnode info /gvins \
    > "$RUN/agent_m_node_info.txt"

echo "===== 10. VERIFY DD FACTORS ====="

grep 'Added DD:' "$RUN/logs/agent_m.log" \
    | tail -10 || true

cleanup
trap - EXIT

echo "===== 11. RESULT COUNTS ====="

wc -l "$RUN/agent_n/"*.csv \
      "$RUN/agent_m/"*.csv 2>/dev/null || true

echo "===== 12. BRIDGE STATISTICS ====="

grep -E 'PEER_SOURCE|BRIDGE_FINAL_STATS' \
    "$RUN/logs/bridge.log" | tail -5

echo "===== 13. VALIDATE COOPERATIVE OUTPUT ====="

test "$(wc -l < "$RUN/agent_n/gnss_result.csv")" -gt 1
test "$(wc -l < "$RUN/agent_m/gnss_result.csv")" -gt 1
test "$(wc -l < "$RUN/agent_m/gnss_dd_result.csv")" -gt 1

grep -q 'PEER_SOURCE=STANDALONE_GVINS' \
    "$RUN/logs/bridge.log"

echo
echo "RUN_DIRECTORY: $RUN"
if ! grep -Eq \
    'DCGVINS_FUSION_STATUS dd_blocks=[1-9][0-9]* dd_dim=[1-9][0-9]* .*solver_usable=1' \
    "$RUN/logs/agent_m.log"
then
    echo "FAILED: No verified usable DD fusion"
    exit 1
fi

echo "ACTUAL_DD_FUSION_VERIFIED"

touch "$RUN/RUN_COMPLETE"

echo "DCGVINS_RELEASE_RUN_COMPLETE"

