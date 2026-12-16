#!/usr/bin/env bash
set -eo pipefail

snapshot=${1:-true}
duration=${2:-20}
probe_topics=${3:-none}
run_dir=$(mktemp -d /tmp/p2-104-sensors.XXXXXX)
launch_pid=""

cleanup() {
  if [[ -n "$launch_pid" ]] && kill -0 "$launch_pid" 2>/dev/null; then
    kill -INT -- "-$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

cd /home/thanos/tennis-robot
source /opt/ros/jazzy/setup.bash
source ros2_ws/install_jazzy/setup.bash
set -u
export TENNIS_ROBOT_ROOT=/home/thanos/tennis-robot

setsid ros2 launch tennis_robot real_sensors.launch.py \
  start_sensor_snapshot:="$snapshot" >"$run_dir/launch.log" 2>&1 &
launch_pid=$!
sleep 20

mapfile -t pids < <(ps -eo pid=,pgid= | awk -v group="$launch_pid" '$2 == group {print $1}')
pid_csv=$(IFS=,; echo "${pids[*]}")
echo "RUN_DIR=$run_dir SNAPSHOT=$snapshot LAUNCH_PID=$launch_pid PIDS=$pid_csv"
ps -o pid,ppid,pgid,pcpu,pmem,nlwp,comm,args -p "$pid_csv"

pidstat -u -r -p "$pid_csv" 1 "$duration" >"$run_dir/pidstat.txt" &
pidstat_pid=$!
mpstat 1 "$duration" >"$run_dir/mpstat.txt" &
mpstat_pid=$!
if [[ "$probe_topics" == "none" ]]; then
  if [[ "$snapshot" == "true" ]]; then
    python3 scripts/sample_sensor_snapshot.py --seconds "$duration" \
      --output "$run_dir/snapshot_samples.json" >"$run_dir/snapshot_summary.json"
  else
    sleep "$duration"
  fi
else
  python3 scripts/probe_sensor_rates.py --seconds "$duration" \
    --topics "$probe_topics" >"$run_dir/rates.json"
fi
wait "$pidstat_pid"
wait "$mpstat_pid"

if [[ -f "$run_dir/rates.json" ]]; then
  echo RATE_RESULTS
  cat "$run_dir/rates.json"
fi
if [[ -f "$run_dir/snapshot_summary.json" ]]; then
  echo SNAPSHOT_SUMMARY
  cat "$run_dir/snapshot_summary.json"
fi
echo PIDSTAT_AVERAGES
grep -E 'Average:.*(ros2|sllidar|camera_node|physical_sensor|sensor_snapshot)' "$run_dir/pidstat.txt" || true
echo SYSTEM_CPU_AVERAGE
grep '^Average:' "$run_dir/mpstat.txt" || true
echo LAUNCH_WARNINGS
grep -Ei 'error|warn|drop|timeout|usb|scan' "$run_dir/launch.log" | tail -80 || true
if [[ "$snapshot" == "true" ]] && [[ -f runtime/robot_sensors.json ]]; then
  echo SNAPSHOT_JSON
  python3 -c 'import json; d=json.load(open("runtime/robot_sensors.json")); print(json.dumps({k:{a:b for a,b in d.get(k,{}).items() if a not in ("data_url","ranges_m")} for k in ("front_camera","front_depth","front_lidar")}, indent=2))'
fi
