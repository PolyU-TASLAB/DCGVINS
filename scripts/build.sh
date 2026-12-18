#!/usr/bin/env bash

set -Ee
set -o pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

WS_M="$(realpath -m "${1:-$HOME/dcgvins_ws}")"
WS_N="$(realpath -m "${2:-$HOME/gvins_peer_ws}")"

GVINS_COMMIT="d2cf40b49c6eb0e6ad3caa4f613713983be3fd74"
GNSS_COMMIT="a2035fec1cc427bba184d25ff1fde8dcf23c9ce1"

test "$WS_M" != "$WS_N"
test -s /opt/ros/noetic/setup.bash

if [ -e "$WS_M" ] || [ -e "$WS_N" ]; then
    echo "Please specify two new workspace paths."
    exit 1
fi

unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH
unset PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH

source /opt/ros/noetic/setup.bash

mkdir -p "$WS_M/src" "$WS_N/src"

echo "===== PREPARE DC-GVINS ====="

for PACKAGE in camera_model feature_tracker estimator
do
    ln -s "$ROOT/$PACKAGE" "$WS_M/src/$PACKAGE"
done

echo "===== INSTALL GNSS COMM ====="

for WS in "$WS_M" "$WS_N"
do
    git clone \
        https://github.com/HKUST-Aerial-Robotics/gnss_comm.git \
        "$WS/src/gnss_comm"

    git -C "$WS/src/gnss_comm" checkout "$GNSS_COMMIT"
done

echo "===== PREPARE STANDALONE PEER GVINS ====="

git clone \
    https://github.com/HKUST-Aerial-Robotics/GVINS.git \
    "$WS_N/src/GVINS"

git -C "$WS_N/src/GVINS" checkout "$GVINS_COMMIT"

git -C "$WS_N/src/GVINS" apply --check \
    "$ROOT/dependencies/agent_n_gvins.patch"

git -C "$WS_N/src/GVINS" apply \
    "$ROOT/dependencies/agent_n_gvins.patch"

echo "===== BUILD DC-GVINS ====="

(
    cd "$WS_M"
    catkin_make -j2 -l2
)

echo "===== BUILD STANDALONE GVINS ====="

(
    cd "$WS_N"
    catkin_make -j2 -l2
)

echo "===== VERIFY EXECUTABLES ====="

for WS in "$WS_M" "$WS_N"
do
    test -x "$WS/devel/lib/gvins/gvins"

    test -x \
        "$WS/devel/lib/gvins_feature_tracker/gvins_feature_tracker"
done

echo "===== VECTOR DD FACTOR TEST ====="

(
    source "$WS_M/devel/setup.bash"

    "$WS_M/devel/lib/gvins/test_gnss_dd_vector_factor"
)

echo "DCGVINS_WORKSPACE: $WS_M"
echo "GVINS_PEER_WORKSPACE: $WS_N"

echo "DCGVINS_BUILD_COMPLETE"
