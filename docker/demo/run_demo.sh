#!/bin/bash
# Headless DRG demo: roscore + lanelet_service + env_model + destination bridge
# on a synthetic Lanelet2 map, driven by drg_demo.py. Exit code 0 on PASS.
set -e
source /opt/ros/melodic/setup.bash
source /opt/catkin_ws/devel/setup.bash

PORT=${ROS_MASTER_PORT:-11311}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
OUT=${DEMO_OUT:-$(mktemp -d -t drg_demo.XXXXXX)}
export DEMO_OUT=${OUT}
export MAPS_DIR=${OUT}/maps
export ROS_LOG_DIR=${OUT}/ros_logs
mkdir -p "${MAPS_DIR}/osm"

ORIGIN_LAT=43.4728
ORIGIN_LON=-80.5400
python /opt/demo/make_map.py "${MAPS_DIR}/osm/drg_demo.osm" ${ORIGIN_LAT} ${ORIGIN_LON}

roscore -p "${PORT}" > "${OUT}/roscore.log" 2>&1 &
CORE_PID=$!
cleanup() {
    kill ${LAUNCH_PID} 2>/dev/null || true
    sleep 2
    kill ${CORE_PID} 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup EXIT
until rostopic list > /dev/null 2>&1; do sleep 0.5; done

# lanelet_service picks the map from /carla/town and the UTM origin from /map_origin
rosparam set /carla/town drg_demo
rosparam set /map_origin/lat ${ORIGIN_LAT}
rosparam set /map_origin/lon ${ORIGIN_LON}

roslaunch pp_env_model lanelet_and_model.launch MAPS_DIR:="${MAPS_DIR}" > "${OUT}/nodes.log" 2>&1 &
LAUNCH_PID=$!

set +e
python /opt/demo/drg_demo.py
RC=$?
echo "----- env_model / lanelet_service messages (from rosout.log) -----"
grep -hE "Serving|Loading|Success|Env Model initialized|Found path|Routing|rebuilt" \
    "${ROS_LOG_DIR}"/latest/rosout.log 2>/dev/null | sed -E 's/^[0-9.]+ //; s/ \[topics:[^]]*\]//; s/ \[[^]]*\.cpp:[0-9]+[^]]*\]//' | head -40
exit ${RC}
