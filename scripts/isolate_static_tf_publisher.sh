#!/usr/bin/env bash
# Read-only by default. Only --take-over can replace the original publisher.
# The parent vehicle launch must not respawn static_tf_publisher during this session.
# TEST_FIXTURE_PID is for isolated-domain automated tests only.
set -Eeuo pipefail
ROOT="${ROOT:-/home/nvidia/Desktop/robotruck/slotA/test_install20260924_2.1}"
INSTALL="$ROOT/install"
ORIGINAL_NODE="/perception/preprocess/static_tf_publisher"
ISOLATED_NODE="/perception/preprocess/static_tf_publisher_original"
ORIGINAL_EXE="$INSTALL/static_tf_publisher/lib/static_tf_publisher/static_tf_publisher_node"
PROXY_EXE="$ROOT/install_calibration/tf_visual_tools/lib/tf_visual_tools/tf_publisher_node"
HELPERS="$ROOT/install_calibration/tf_visual_tools/lib/tf_visual_tools"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
set +u
source /opt/ros/humble/setup.bash
source "$INSTALL/setup.bash"
set -u

mode=check
case "${1:-}" in
  ''|--check) ;;
  --take-over) mode=take-over ;;
  *) echo "Usage: $0 [--check|--take-over]" >&2; exit 2 ;;
esac
for executable in "$ORIGINAL_EXE" "$PROXY_EXE" "$HELPERS/resolve_original_parameters.py" "$HELPERS/verify_tf_restoration.py"; do
  [[ -x "$executable" ]] || { echo "Missing executable: $executable" >&2; exit 1; }
done
process_domain() {
  python3 -c 'import sys; e=dict(x.split(b"=",1) for x in open("/proc/"+sys.argv[1]+"/environ","rb").read().split(b"\0") if b"=" in x); print(int(e.get(b"ROS_DOMAIN_ID", b"0")))' "$1"
}
mapfile -t candidates < <(pgrep -f '^/.*/static_tf_publisher_node .*__node:=static_tf_publisher( |$)' || true)
original_pids=()
for pid in "${candidates[@]}"; do
  [[ "$(process_domain "$pid")" == "$ROS_DOMAIN_ID" ]] && original_pids+=("$pid")
done
if [[ -n "${TEST_FIXTURE_PID:-}" ]]; then
  [[ "$ROS_DOMAIN_ID" != 0 ]] || { echo "Test fixtures require a nonzero ROS_DOMAIN_ID." >&2; exit 1; }
  [[ "${#original_pids[@]}" -eq 1 && "${original_pids[0]}" == "$TEST_FIXTURE_PID" ]] || {
    echo "Refusing: fixture PID $TEST_FIXTURE_PID does not match discovered publisher(s): ${original_pids[*]:-none}." >&2; exit 1; }
fi
if [[ "${#original_pids[@]}" -ne 1 ]]; then
  echo "Refusing: expected exactly one original publisher; found ${#original_pids[@]} (${original_pids[*]:-none})." >&2
  exit 1
fi
original_pid="${original_pids[0]}"
original_exe="$(readlink -f "/proc/$original_pid/exe")"
ORIGINAL_EXE="$(readlink -f "$ORIGINAL_EXE")"
PROXY_EXE="$(readlink -f "$PROXY_EXE")"
if [[ "$original_exe" != "$ORIGINAL_EXE" ]]; then
  echo "Refusing: unexpected original binary $original_exe." >&2
  exit 1
fi
# Parameters are reconstructed from the resolved snapshot, including launch temp YAML.
backup_dir="$ROOT/calibration_backup"
mkdir -p "$backup_dir"
stamp="$(date +%Y%m%d_%H%M%S)"
baseline="$backup_dir/static_tf_publisher_baseline_$stamp.yaml"
resolved="$backup_dir/static_tf_publisher_resolved_$stamp.yaml"
python3 "$HELPERS/verify_tf_restoration.py" --snapshot "$baseline"
python3 "$HELPERS/resolve_original_parameters.py" "$original_pid" static_tf_publisher "$resolved"
cp "/proc/$original_pid/cmdline" "$backup_dir/static_tf_publisher_argv_$stamp.bin"
# These files contain calibration parameters, not private credentials.
chmod 600 "$baseline" "$resolved" "$backup_dir/static_tf_publisher_argv_$stamp.bin"
mapfile -t candidates < <(pgrep -f '^/.*/tf_visual_tools/lib/tf_visual_tools/tf_publisher_node' || true)
conflicts=()
for pid in "${candidates[@]}"; do
  domain="$(process_domain "$pid")"
  [[ "$domain" == "$ROS_DOMAIN_ID" ]] && conflicts+=("$pid")
done
mapfile -t candidates < <(pgrep -x rviz2 || true)
rviz_pids=()
for pid in "${candidates[@]}"; do
  domain="$(process_domain "$pid")"
  [[ "$domain" == "$ROS_DOMAIN_ID" ]] && rviz_pids+=("$pid")
done
if [[ "${#conflicts[@]}" -ne 0 ]]; then
  echo "Refusing: old tf_publisher_node PID(s) ${conflicts[*]} must be stopped explicitly." >&2
  exit 1
fi
if [[ "${#rviz_pids[@]}" -ne 0 ]]; then
  echo "Refusing: close old RViz first (PID(s) ${rviz_pids[*]}), then start the isolated calibration UI." >&2
  exit 1
fi
if [[ "$mode" == check ]]; then
  echo "Preflight passed. Original PID $original_pid."
  echo "Baseline: $baseline"
  echo "Resolved parameters: $resolved"
  echo "No nodes, topics or vehicle configuration changed."
  exit 0
fi
printf 'Type STATIONARY to take over TF only while the vehicle is stationary: '
read -r confirmation
[[ "$confirmation" == STATIONARY ]] || { echo "Cancelled; no nodes changed."; exit 1; }
original_parent="$(awk '/^PPid:/{print $2}' "/proc/$original_pid/status")"
if [[ "$original_parent" != 1 ]]; then
  echo "Original publisher has launch parent PID $original_parent. Verified launch does not set respawn." >&2
fi
replacement_pid=''
proxy_pid=''
restore_pid=''
restored=false
owns=false
stop_pid() {
  local pid="${1:-}"
  local force="${2:-}"
  [[ -n "$pid" ]] || return 0
  # Never signal a recycled PID belonging to a different process.
  local expected_exe="${pid_exe[$pid]:-}"
  if [[ -n "$expected_exe" && "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" != "$expected_exe" ]]; then
    echo "PID $pid no longer belongs to the expected publisher." >&2
    return 1
  fi
  if ! kill -0 "$pid" 2>/dev/null; then
    wait "$pid" 2>/dev/null || true
    return 0
  fi
  kill -INT "$pid"
  for _ in {1..50}; do
    if ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      return 0
    fi
    sleep 0.1
  done
  echo "Publisher PID $pid did not stop after SIGINT." >&2
  if [[ "$force" == force ]]; then
    local current_exe
    local current_domain
    current_exe="$(readlink -f "/proc/$pid/exe" 2>/dev/null)"
    if [[ -z "$current_exe" ]] || ! kill -0 "$pid" 2>/dev/null; then
      wait "$pid" 2>/dev/null || true
      return 0
    fi
    if ! current_domain="$(process_domain "$pid")"; then
      if ! kill -0 "$pid" 2>/dev/null; then
        wait "$pid" 2>/dev/null || true
        return 0
      fi
      return 1
    fi
    [[ "$current_exe" == "$expected_exe" ]] || return 1
    [[ "$current_domain" == "$ROS_DOMAIN_ID" ]] || return 1
    echo "Using SIGTERM fallback on verified PID $pid." >&2
    kill -TERM "$pid"
    for _ in {1..50}; do
      if ! kill -0 "$pid" 2>/dev/null; then
        wait "$pid" 2>/dev/null || true
        return 0
      fi
      sleep 0.1
    done
  fi
  return 1
}
declare -A pid_exe
pid_exe[$original_pid]="$ORIGINAL_EXE"
start_original() {
  # Keep a valid child PID while preventing terminal HUP from killing it later.
  trap '' HUP
  "$ORIGINAL_EXE" --ros-args -r __node:=static_tf_publisher \
    -r __ns:=/perception/preprocess \
    --params-file "$resolved" >"$ROOT/tf_original_restored.log" 2>&1 < /dev/null &
  restore_pid=$!
  pid_exe[$restore_pid]="$ORIGINAL_EXE"
  trap - HUP
}
wait_alive() {
  local pid="$1"
  sleep 1
  if kill -0 "$pid" 2>/dev/null; then return 0; fi
  echo "Restored publisher PID $pid exited." >&2
  return 1
}
restore() {
  if [[ "$restored" == true ]]; then return 0; fi
  # Always remove our proxy before the original resumes its normal topics.
  # Always stop both replacements, even if one exited unexpectedly.
  stop_pid "$proxy_pid" force || true
  proxy_pid=''
  stop_pid "$replacement_pid" force || true
  replacement_pid=''
  if [[ "$owns" != true ]]; then
    echo "Original publisher was never stopped; no duplicate original started." >&2
    return 0
  fi
  start_original
  if wait_alive "$restore_pid" && python3 "$HELPERS/verify_tf_restoration.py" --verify "$baseline"; then
    restored=true
  echo "Original publisher restored as PID $restore_pid. Original launch is not resumed."
    return 0
  fi
  echo "RESTORE NOT VERIFIED. Keep vehicle stationary. Do not start another publisher." >&2
  echo "Inspect $ROOT/tf_original_restored.log and baseline $baseline." >&2
  return 1
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM HUP
  if restore; then
    exit "$status"
  else
    exit 1
  fi
}
trap cleanup EXIT INT TERM HUP
# A signal trap must leave wait -n explicitly. Merely returning from the trap
# would resume waiting and could leave the original publisher stopped.
interrupt() {
  trap - INT TERM HUP
  echo "Interrupt received; restoring original publisher." >&2
  exit 130
}
trap interrupt INT TERM HUP

# Start isolated publisher first: no competing /tf or /tf_static publisher exists yet.
"$ORIGINAL_EXE" --ros-args -r __node:=static_tf_publisher_original \
  -r __ns:=/perception/preprocess \
  -r /tf:=/tf_original -r /tf_static:=/tf_static_original \
  --params-file "$resolved" >"$ROOT/tf_original_isolated.log" 2>&1 &
replacement_pid=$!
pid_exe[$replacement_pid]="$ORIGINAL_EXE"
sleep 1
kill -0 "$replacement_pid" || { echo "Isolated publisher failed; original remains untouched." >&2; exit 1; }
python3 "$HELPERS/verify_tf_restoration.py" --verify "$baseline" \
  --compare-node "$ISOLATED_NODE" || {
  echo "Isolated publisher parameters/TF differ from baseline; original remains untouched." >&2
  exit 1
}
"$PROXY_EXE" --ros-args -r __node:=tf_calibration_proxy \
  -p manage_existing_tf:=true \
  -p managed_children:='[top_lidar_frame,left_lidar_frame,right_lidar_frame]' \
  >"$ROOT/tf_calibration_proxy.log" 2>&1 &
proxy_pid=$!
pid_exe[$proxy_pid]="$PROXY_EXE"
sleep 2
kill -0 "$proxy_pid" || { echo "Proxy failed; original remains untouched." >&2; exit 1; }
# Only after both replacements are alive do we stop the original.
if ! stop_pid "$original_pid" force; then
  echo "Original stop failed; cleaning up only replacement processes; no duplicate will be started." >&2
  exit 1
fi
owns=true
echo "Calibration proxy active. Start isolated calibration RViz with start_publisher:=false."
echo "Original parameters/TF snapshot: $baseline"
echo "Ctrl-C restores the original publisher. Vehicle launch remains stopped for this node."
set +e
wait -n "$replacement_pid" "$proxy_pid"
status=$?
set -e
echo "A calibration process exited (status $status); restoring original publisher." >&2
exit "$status"
