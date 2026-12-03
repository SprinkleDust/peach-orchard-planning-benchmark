#!/usr/bin/env bash
# Isolated, headless replay for a supplementary LiDAR--IMU recording.
set -eo pipefail
if [[ $# -lt 3 ]]; then
    printf '%s\n' 'Usage: bash replay_lego.sh BAG LEGO_WORKSPACE OUTPUT [DURATION] [START]' >&2
    exit 2
fi
bag=$(realpath -- "$1")
lego_workspace=$(realpath -- "$2")
out=$3
duration=${4:-60}
start=${5:-0}
port=${LEGO_ROS_PORT:-11381}
mkdir -p -- "$out"
out=$(cd -- "$out" && pwd)
echo "Replay output: $out"

source /opt/ros/noetic/setup.bash
source "$lego_workspace/devel/setup.bash"
export ROS_MASTER_URI="http://127.0.0.1:$port"
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME

stop_process() {
    if [[ -n "$1" ]] && kill -0 "$1" 2>/dev/null; then
        kill -INT "$1" 2>/dev/null || true
        wait "$1" || true
    fi
}
cleanup() {
    stop_process "${recorder_pid:-}"
    stop_process "${launch_pid:-}"
    stop_process "${master_pid:-}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

python3 - "$port" >"$out/network.log" 2>&1 <<'PY' || {
import socket
import sys

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
    listener.bind(("127.0.0.1", int(sys.argv[1])))
PY
    cat "$out/network.log" >&2
    exit 1
}

cat >"$out/headless.launch" <<'XML'
<launch>
  <param name="/use_sim_time" value="true" />
  <node pkg="lego_loam" type="imageProjection" name="imageProjection" required="true" />
  <node pkg="lego_loam" type="featureAssociation" name="featureAssociation" required="true" />
  <node pkg="lego_loam" type="mapOptmization" name="mapOptmization" required="true" />
  <node pkg="lego_loam" type="transformFusion" name="transformFusion" required="true" />
</launch>
XML

roscore -p "$port" >"$out/master.log" 2>&1 &
master_pid=$!
for attempt in $(seq 1 30); do
    if timeout 2 rosparam get /rosversion >/dev/null 2>&1; then break; fi
    if ! kill -0 "$master_pid" 2>/dev/null; then break; fi
    sleep 0.5
done
if ! timeout 2 rosparam get /rosversion >/dev/null 2>&1; then
    tail -20 "$out/master.log" >&2
    exit 1
fi

roslaunch "$out/headless.launch" >"$out/lego.log" 2>&1 &
launch_pid=$!
rosbag record -O "$out/lego_odometry.bag" /aft_mapped_to_init >"$out/record.log" 2>&1 &
recorder_pid=$!
for attempt in $(seq 1 30); do
    nodes=$(timeout 2 rosnode list 2>/dev/null || true)
    if grep -qx '/transformFusion' <<<"$nodes" &&
       grep -qx '/imageProjection' <<<"$nodes" &&
       grep -q '^/record_' <<<"$nodes"; then
        break
    fi
    if ! kill -0 "$launch_pid" 2>/dev/null || ! kill -0 "$recorder_pid" 2>/dev/null; then
        break
    fi
    sleep 0.5
done
if ! grep -qx '/transformFusion' <<<"$nodes" ||
   ! grep -qx '/imageProjection' <<<"$nodes" ||
   ! grep -q '^/record_' <<<"$nodes"; then
    printf '%s\n' 'Nodes did not become ready. Check lego.log and record.log.' >&2
    exit 1
fi

rosbag play --clock --rate 0.5 --delay 2 --start "$start" --duration "$duration" \
    "$bag" --topics /velodyne_points /imu/data >"$out/play.log" 2>&1
sleep 2
stop_process "$recorder_pid"
recorder_pid=
/usr/bin/python3 - "$out" <<'PY'
from pathlib import Path
import sys

import rosbag

directory = Path(sys.argv[1])
topic = "/aft_mapped_to_init"
with rosbag.Bag(str(directory / "lego_odometry.bag")) as bag:
    count = bag.get_message_count(topic)
    if not count:
        sys.exit("LeGO-LOAM produced no mapped odometry. Check lego.log and play.log.")
    with (directory / "lego_odometry.tum").open("w") as output:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            fields = (msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            output.write(" ".join(f"{value:.9f}" for value in fields) + "\n")
print(f"Captured {count} mapped poses in {directory / 'lego_odometry.tum'}")
PY
