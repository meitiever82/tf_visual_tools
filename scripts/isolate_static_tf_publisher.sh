#!/usr/bin/env bash
# Runtime-only TF publisher isolation. Original source and launch files are unchanged.
set -Eeuo pipefail
usage() {
  cat <<'EOF'
Usage: isolate_static_tf_publisher.sh [--check|--take-over] --node FULL_NODE_NAME --executable PUBLISHER_EXECUTABLE [options]
  --proxy PATH             tf_publisher_node (default: installed tf_visual_tools)
  --source-setup PATH      source original workspace before --check or takeover
  --name NAME              replacement node basename (default: original name + _original)
  --backup-dir PATH        parameter/TF snapshots (default: ./calibration_backup)
  --pgrep REGEX            exact full command-line regex for the original publisher
  --require-stationary     require typing STATIONARY before --take-over
  --confirm-no-respawn     confirm original parent will not restart the publisher
  --test-fixture-pid PID   isolated-domain test fixture; requires nonzero ROS_DOMAIN_ID
  --observe-seconds SEC    original TF baseline observation window (default: 30)

--check never changes nodes. --take-over replaces only the specified publisher.
The parent launch must not respawn it. All other vehicle nodes remain untouched.
EOF
}
mode=check
node_name=''
executable=''
proxy=''
source_setup=''
replacement_name=''
backup_dir="$PWD/calibration_backup"
pgrep_pattern=''
require_stationary=false
confirm_no_respawn=false
fixture_pid=''
observe_seconds=30
while [[ $# -gt 0 ]]; do
  case "$1" in
    --check) mode=check; shift ;;
    --take-over) mode=take-over; shift ;;
    --node) node_name="$2"; shift 2 ;;
    --executable) executable="$2"; shift 2 ;;
    --proxy) proxy="$2"; shift 2 ;;
    --source-setup) source_setup="$2"; shift 2 ;;
    --name) replacement_name="$2"; shift 2 ;;
    --backup-dir) backup_dir="$2"; shift 2 ;;
    --pgrep) pgrep_pattern="$2"; shift 2 ;;
    --require-stationary) require_stationary=true; shift ;;
    --confirm-no-respawn) confirm_no_respawn=true; shift ;;
    --test-fixture-pid) fixture_pid="$2"; shift 2 ;;
    --observe-seconds) observe_seconds="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
[[ "$node_name" != */ && "$node_name" != */*//* ]] || { echo 'Invalid node name.' >&2; exit 2; }
[[ "$node_name" == /* && "$node_name" != */ ]] || { echo '--node must be an absolute ROS node name.' >&2; exit 2; }
[[ -x "$executable" ]] || { echo "Missing publisher executable: $executable" >&2; exit 2; }
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
proxy="${proxy:-$script_dir/tf_publisher_node}"
[[ -x "$proxy" && -x "$script_dir/resolve_original_parameters.py" && -x "$script_dir/verify_tf_restoration.py" ]] || {
  echo 'Missing proxy or helper executables.' >&2; exit 1; }
set +u
source /opt/ros/humble/setup.bash
if [[ -n "$source_setup" ]]; then source "$source_setup"; fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
namespace="${node_name%/*}"
original_name="${node_name##*/}"
replacement_name="${replacement_name:-${original_name}_original}"
isolated_node="$namespace/$replacement_name"
executable="$(readlink -f "$executable")"
proxy="$(readlink -f "$proxy")"
process_domain() {
  python3 -c 'import sys
try:
 e=dict(x.split(b"=",1) for x in open("/proc/"+sys.argv[1]+"/environ","rb").read().split(b"\0") if b"=" in x); print(int(e.get(b"ROS_DOMAIN_ID", b"0")))
except (FileNotFoundError, PermissionError, ProcessLookupError): print(-1)' "$1"
}
if [[ -n "$pgrep_pattern" ]]; then
  mapfile -t candidates < <(pgrep -f "$pgrep_pattern" || true)
else
  mapfile -t candidates < <(pgrep -f "(^| )__node:=${original_name}( |$)" || true)
fi
original_pids=()
for pid in "${candidates[@]}"; do
  [[ "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "$executable" ]] || continue
  [[ "$(process_domain "$pid")" == "$ROS_DOMAIN_ID" ]] || continue
  original_pids+=("$pid")
done
[[ "${#original_pids[@]}" -eq 1 ]] || { echo "Expected exactly one original publisher; found ${original_pids[*]:-none}." >&2; exit 1; }
original_pid="${original_pids[0]}"
original_parent="$(awk '/^PPid:/{print $2}' "/proc/$original_pid/status")"
if [[ -n "$fixture_pid" ]]; then
  [[ "$ROS_DOMAIN_ID" != 0 && "$fixture_pid" == "$original_pid" ]] || { echo 'Invalid isolated test fixture.' >&2; exit 1; }
fi
mkdir -p "$backup_dir"
stamp="$(date +%Y%m%d_%H%M%S)"
baseline="$backup_dir/${original_name}_baseline_$stamp.yaml"
resolved="$backup_dir/${original_name}_resolved_$stamp.yaml"
python3 "$script_dir/verify_tf_restoration.py" --snapshot "$baseline" --node "$node_name" --observe-seconds "$observe_seconds"
python3 "$script_dir/resolve_original_parameters.py" "$original_pid" "$node_name" "$resolved"
python3 "$script_dir/inspect_tf_publishers.py" --require-source "$node_name" --expected-snapshot "$baseline" || exit 1
cp "/proc/$original_pid/cmdline" "$backup_dir/${original_name}_argv_$stamp.bin"
context="$backup_dir/${original_name}_context_$stamp.bin"
python3 -c 'import os, pathlib, sys
proc = pathlib.Path("/proc") / sys.argv[1]
names = ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION", "RMW_FASTRTPS_USE_QOS_FROM_XML", "FASTRTPS_DEFAULT_PROFILES_FILE", "CYCLONEDDS_URI", "ROS_DISCOVERY_SERVER", "TAKEOVER_CONTEXT_OUTPUT")
environment = dict(item.split(b"=", 1) for item in (proc / "environ").read_bytes().split(b"\0") if b"=" in item)
saved = [name.encode() + b"=" + environment[name.encode()] for name in names if name.encode() in environment]
pathlib.Path(sys.argv[2]).write_bytes(b"cwd=" + os.fsencode(os.path.realpath(proc / "cwd")) + b"\0" + b"\0".join(saved) + b"\0")' "$original_pid" "$context"
chmod 600 "$baseline" "$resolved" "$backup_dir/${original_name}_argv_$stamp.bin" "$context"
mapfile -t old_proxies < <(pgrep -f '(^|/)tf_publisher_node( |$)' || true)
for pid in "${old_proxies[@]}"; do
  [[ -e "/proc/$pid/exe" && "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "$proxy" ]] || continue
  [[ "$(process_domain "$pid")" == "$ROS_DOMAIN_ID" ]] && { echo "Stop old TF proxy PID $pid explicitly." >&2; exit 1; }
done
if [[ "$mode" == check ]]; then
  python3 "$script_dir/publisher_command.py" --cmdline "$backup_dir/${original_name}_argv_$stamp.bin" \
    --executable "$executable" --node "$node_name" --parameters "$resolved" --isolated --isolated-node "$isolated_node" \
    >"$backup_dir/${original_name}_isolated_command_$stamp.bin"
  echo "Preflight passed. No nodes, topics or source files changed."
  echo "Baseline: $baseline"
  exit 0
fi
if [[ "$original_parent" != 1 ]]; then
  if [[ -n "$fixture_pid" ]]; then
    echo 'Test parent must not respawn this fixture.'
  else
    echo 'Original publisher has a parent launch. Confirm it does not respawn before takeover.' >&2
  fi
fi
if [[ -z "$fixture_pid" && "$confirm_no_respawn" != true ]]; then
  echo 'Refusing takeover without --confirm-no-respawn. Disable parent respawn first.' >&2
  exit 1
fi
if [[ "$require_stationary" == true ]]; then
  printf 'Type STATIONARY to replace only this TF publisher: '
  read -r confirmation
  [[ "$confirmation" == STATIONARY ]] || { echo 'Cancelled.'; exit 1; }
fi
[[ "$original_parent" == 1 ]] || echo "Original publisher parent PID: $original_parent. Respawn must be disabled."
python3 "$script_dir/publisher_command.py" --cmdline "$backup_dir/${original_name}_argv_$stamp.bin" \
  --executable "$executable" --node "$node_name" --parameters "$resolved" \
  >"$backup_dir/${original_name}_restored_command_$stamp.bin"
  python3 "$script_dir/publisher_command.py" --cmdline "$backup_dir/${original_name}_argv_$stamp.bin" \
    --executable "$executable" --node "$node_name" --parameters "$resolved" --isolated --isolated-node "$isolated_node" \
  >"$backup_dir/${original_name}_isolated_command_$stamp.bin"
chmod 600 "$backup_dir/${original_name}_"*"_command_$stamp.bin"
replacement_pid=''
proxy_pid=''
restore_pid=''
restored=false
owns=false
declare -A pid_exe
declare -A pid_start
pid_exe[$original_pid]="$executable"
pid_start[$original_pid]="$(awk '{print $22}' "/proc/$original_pid/stat")"
record_pid() {
  pid_exe[$1]="$2"
  pid_start[$1]="$(awk '{print $22}' "/proc/$1/stat")"
}
stop_pid() {
  local pid="${1:-}" force="${2:-}" current_domain state
  echo "Stopping managed PID ${pid:-none} ($force)." >&2
  [[ -n "$pid" ]] || return 0
  [[ -e "/proc/$pid/exe" ]] || { wait "$pid" 2>/dev/null || true; return 0; }
  [[ "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "${pid_exe[$pid]}" ]] || { echo "PID $pid identity changed." >&2; return 1; }
  [[ "$(awk '{print $22}' "/proc/$pid/stat")" == "${pid_start[$pid]:-}" ]] || { echo "PID $pid start time changed." >&2; return 1; }
  kill -0 "$pid" 2>/dev/null || { wait "$pid" 2>/dev/null || true; return 0; }
  kill -INT "$pid"
  for _ in {1..50}; do
    state="$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null || true)"
    [[ "$state" != Z ]] || { wait "$pid" 2>/dev/null || true; return 0; }
    [[ -e "/proc/$pid/exe" ]] || { wait "$pid" 2>/dev/null || true; return 0; }
    kill -0 "$pid" 2>/dev/null || { wait "$pid" 2>/dev/null || true; return 0; }
    [[ "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "${pid_exe[$pid]}" &&
       "$(awk '{print $22}' "/proc/$pid/stat")" == "${pid_start[$pid]:-}" ]] || { echo "Managed PID $pid changed during stop wait." >&2; return 1; }
    sleep 0.1
  done
  [[ "$force" == force ]] || return 1
  current_domain="$(process_domain "$pid")"
  [[ "$current_domain" == "$ROS_DOMAIN_ID" && "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "${pid_exe[$pid]}" ]] || return 1
  echo "Using SIGTERM fallback on verified PID $pid." >&2
  kill -TERM "$pid"
  for _ in {1..50}; do
    state="$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null || true)"
    [[ "$state" != Z ]] || { wait "$pid" 2>/dev/null || true; return 0; }
    [[ -e "/proc/$pid/exe" ]] || { wait "$pid" 2>/dev/null || true; return 0; }
    kill -0 "$pid" 2>/dev/null || { wait "$pid" 2>/dev/null || true; return 0; }
    [[ "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" == "${pid_exe[$pid]}" &&
       "$(awk '{print $22}' "/proc/$pid/stat")" == "${pid_start[$pid]:-}" ]] || { echo "Managed PID $pid changed during stop wait." >&2; return 1; }
    sleep 0.1
  done
  echo "Unable to stop managed PID $pid: exe=$(readlink -f "/proc/$pid/exe" 2>/dev/null || true) expected=${pid_exe[$pid]:-} start=$(awk '{print $22}' "/proc/$pid/stat" 2>/dev/null || true) expected_start=${pid_start[$pid]:-} state=$(awk '{print $3}' "/proc/$pid/stat" 2>/dev/null || true)" >&2
  return 1
}
wait_alive() {
  sleep 1
  kill -0 "$1" 2>/dev/null
}
start_original() {
  python3 "$script_dir/restart_publisher.py" --context "$context" --executable "$executable" \
    --argv "$backup_dir/${original_name}_restored_command_$stamp.bin" --log "$backup_dir/${original_name}_restored.log" \
    --pid-file "$backup_dir/restored_$stamp.pid"
  restore_pid="$(<"$backup_dir/restored_$stamp.pid")"
  record_pid "$restore_pid" "$executable"
}
restore() {
  [[ "$restored" == false ]] || return 0
  local cleanup_failed=false
  stop_pid "$proxy_pid" force || { local result=$?; echo "Proxy stop returned $result: $(ps -o pid,ppid,stat,args -p "$proxy_pid" 2>/dev/null || true)" >&2; cleanup_failed=true; }
  proxy_pid=''
  stop_pid "$replacement_pid" force || { echo "Isolated stop returned $?." >&2; cleanup_failed=true; }
  replacement_pid=''
  if [[ "$owns" != true ]]; then echo 'Original publisher was never stopped.'; return 0; fi
  if [[ "$cleanup_failed" == true ]]; then
    echo 'RESTORE BLOCKED: proxy or isolated publisher could not be stopped. Do not start another publisher.' >&2
    return 1
  fi
  if ! start_original; then
    echo 'RESTORE NOT VERIFIED: original publisher could not be started.' >&2
    return 1
  fi
  if wait_alive "$restore_pid" && [[ "$(process_domain "$restore_pid")" == "$ROS_DOMAIN_ID" ]] &&
     python3 "$script_dir/inspect_tf_publishers.py" --require-source "$node_name" --expected-snapshot "$baseline" &&
     python3 "$script_dir/verify_tf_restoration.py" --verify "$baseline" --node "$node_name" --ignore-dynamic-values; then
    restored=true
    echo "Original publisher restored as PID $restore_pid. Original launch is not resumed."
    return 0
  fi
  echo 'RESTORE NOT VERIFIED. Do not move the vehicle or start another publisher.' >&2
  return 1
}
cleanup() {
  local status=$?
  trap - EXIT INT TERM HUP
  restore || status=1
  exit "$status"
}
trap cleanup EXIT
interrupt() {
  trap - EXIT INT TERM HUP
  echo 'Restoring original publisher.'
  local status=130
  restore || status=1
  exit "$status"
}
trap interrupt INT TERM HUP
python3 "$script_dir/restart_publisher.py" --context "$context" --executable "$executable" \
  --argv "$backup_dir/${original_name}_isolated_command_$stamp.bin" --log "$backup_dir/${original_name}_isolated.log" \
  --pid-file "$backup_dir/isolated_$stamp.pid"
replacement_pid="$(<"$backup_dir/isolated_$stamp.pid")"
record_pid "$replacement_pid" "$executable"
wait_alive "$replacement_pid" || { echo 'Isolated publisher failed; original remains untouched.' >&2; exit 1; }
python3 "$script_dir/verify_tf_restoration.py" --verify "$baseline" --node "$node_name" --compare-node "$isolated_node" \
  --isolated-topics --ignore-dynamic-values || {
  echo 'Isolated publisher differs from baseline; original remains untouched.' >&2; exit 1; }
"$proxy" --ros-args -r __node:=tf_calibration_proxy -p manage_existing_tf:=true -p forwarding_enabled:=false \
  >"$backup_dir/tf_proxy.log" 2>&1 &
proxy_pid=$!
record_pid "$proxy_pid" "$proxy"
wait_alive "$proxy_pid" || { echo 'Proxy failed; original remains untouched.' >&2; exit 1; }
python3 "$script_dir/inspect_tf_publishers.py" --require-exclusive --expected-snapshot "$baseline" \
  --require-isolated-node "$isolated_node" --allow-formal-node "$node_name" || {
  echo 'TF topology is not exclusively proxied; original remains untouched.' >&2; exit 1; }
owns=true
stop_pid "$original_pid" force || { echo 'Original stop failed; attempting restoration.' >&2; exit 1; }
python3 "$script_dir/inspect_tf_publishers.py" --require-exclusive --forwarded-only --expected-snapshot "$baseline" \
  --require-isolated-node "$isolated_node" || exit 1
python3 "$script_dir/set_ros_parameter.py" /tf_calibration_proxy forwarding_enabled true
echo "TF proxy active for $node_name. Ctrl-C restores the original publisher."
while true; do
  for pid in "$replacement_pid" "$proxy_pid"; do
    if [[ ! -e "/proc/$pid/exe" ]] ||
       [[ "$(readlink -f "/proc/$pid/exe" 2>/dev/null)" != "${pid_exe[$pid]}" ]] ||
       [[ "$(awk '{print $22}' "/proc/$pid/stat")" != "${pid_start[$pid]}" ]]; then
      echo "A managed proxy process exited or changed identity; restoring original publisher." >&2
      exit 1
    fi
  done
  sleep 0.1
done
