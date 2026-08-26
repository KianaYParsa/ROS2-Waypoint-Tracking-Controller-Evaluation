#!/usr/bin/env bash
set -uo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
target_runs=10
timeout_seconds=240
gazebo_wait_seconds=8
post_metrics_wait_seconds=2
max_new_attempts_per_pair=12

session_id="$(date +%Y%m%d_%H%M%S)"
log_root="$workspace_dir/test_logs/final_10runs"
log_dir="$log_root/$session_id"
master_log="$log_dir/final_10runs.log"
run_records="$log_dir/run_records.tsv"
incomplete_dir="$log_dir/incomplete_csv"
final_report="$workspace_dir/results/final_10runs_report.txt"
baseline_hashes="$log_dir/original_27_file_hashes.sha256"

controllers=(follow_the_carrot pure_pursuit stanley)
routes=(easy medium hard)

mkdir -p "$log_dir" "$incomplete_dir" "$workspace_dir/results"
printf 'controller\troute\tordinal_run\tattempt\tstatus\treason\trun_file_id\txypose_file\tmetrics_file\n' > "$run_records"
find "$workspace_dir/results" -mindepth 3 -maxdepth 3 -type f \
  \( -name 'tmp*_xypose.csv' -o -name 'tmp*_metrics.csv' \) -print0 \
  | sort -z | xargs -0 sha256sum > "$baseline_hashes"

gazebo_pid=""
controller_pid=""

log()
{
  printf '[%(%Y-%m-%d %H:%M:%S)T] %s\n' -1 "$*" | tee -a "$master_log"
}

matching_runtime_pids()
{
  local pattern
  local pid
  local -A seen=()
  local patterns=(
    'ign gazebo.*ackermann_steering.sdf'
    'ign gazebo (server|gui)'
    'ros2 launch sim_wayp_plan_tools controller_with_csv.launch.py'
    '/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge.*/model/vehicle_blue'
    "$workspace_dir/install/wayp_plan_tools/lib/wayp_plan_tools/(single_goal_pursuit|stanley_control|follow_the_carrot|waypoint_to_target|waypoint_loader)"
    "$workspace_dir/install/sim_wayp_plan_tools/lib/sim_wayp_plan_tools/(pose_arr_to_tf|csv_saver|visuals|vehicle_marker_node)"
    '/opt/ros/humble/lib/rviz2/rviz2.*sim_wayp_plan_tools/rviz/rviz1.rviz'
  )

  for pattern in "${patterns[@]}"; do
    while read -r pid; do
      [[ -n "$pid" ]] || continue
      [[ "$pid" -eq "$$" || "$pid" -eq "$PPID" ]] && continue
      seen["$pid"]=1
    done < <(pgrep -f "$pattern" 2>/dev/null || true)
  done

  printf '%s\n' "${!seen[@]}" | sed '/^$/d'
}

clean_runtime_processes()
{
  local pid
  local pids=()

  mapfile -t pids < <(matching_runtime_pids)
  if ((${#pids[@]} == 0)); then
    return
  fi

  log "Cleaning ${#pids[@]} stale project runtime process(es)"
  for pid in "${pids[@]}"; do
    kill -INT "$pid" 2>/dev/null || true
  done
  sleep 2

  mapfile -t pids < <(matching_runtime_pids)
  for pid in "${pids[@]}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 1
}

stop_process_group()
{
  local pid="$1"
  [[ -n "$pid" ]] || return
  if kill -0 "$pid" 2>/dev/null; then
    kill -INT -- "-$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  fi
}

cleanup_current_run()
{
  set +e
  stop_process_group "$controller_pid"
  stop_process_group "$gazebo_pid"
  sleep 2
  clean_runtime_processes
  [[ -n "$controller_pid" ]] && wait "$controller_pid" 2>/dev/null || true
  [[ -n "$gazebo_pid" ]] && wait "$gazebo_pid" 2>/dev/null || true
  controller_pid=""
  gazebo_pid=""
}

on_exit()
{
  cleanup_current_run
}

on_signal()
{
  log "Collection interrupted by signal"
  exit 130
}

trap on_exit EXIT
trap on_signal INT TERM

complete_count()
{
  local folder="$1"
  local metrics
  local run_id
  local count=0

  for metrics in "$folder"/tmp*_metrics.csv; do
    [[ -s "$metrics" ]] || continue
    run_id="$(basename "$metrics" _metrics.csv)"
    [[ -s "$folder/${run_id}_xypose.csv" ]] && count=$((count + 1))
  done
  printf '%d\n' "$count"
}

csv_pair_is_valid()
{
  local metrics_file="$1"
  local xypose_file="$2"
  local avg
  local max
  local rows

  [[ -s "$metrics_file" && -s "$xypose_file" ]] || return 1
  avg="$(awk -F, '$1 == "AVG_LAT_DISTANCE" {print $2; exit}' "$metrics_file")"
  max="$(awk -F, '$1 == "MAX_LAT_DISTANCE" {print $2; exit}' "$metrics_file")"
  rows="$(awk 'END {print NR}' "$xypose_file")"
  [[ "$avg" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || return 1
  [[ "$max" =~ ^-?[0-9]+([.][0-9]+)?$ ]] || return 1
  [[ "$rows" -gt 2 ]] || return 1
}

quarantine_new_files()
{
  local folder="$1"
  local controller="$2"
  local route="$3"
  local attempt="$4"
  local candidate
  local destination

  for candidate in "$folder"/tmp*_xypose.csv "$folder"/tmp*_metrics.csv; do
    [[ -e "$candidate" ]] || continue
    if [[ -z "${files_before[$candidate]+present}" ]]; then
      destination="$incomplete_dir/${controller}_${route}_attempt${attempt}_$(basename "$candidate")"
      mv -- "$candidate" "$destination"
      log "Quarantined incomplete new file: $destination"
    fi
  done
}

record_failure()
{
  local controller="$1"
  local route="$2"
  local ordinal="$3"
  local attempt="$4"
  local reason="$5"
  printf '%s\t%s\t%s\t%s\tfailed\t%s\t\t\t\n' \
    "$controller" "$route" "$ordinal" "$attempt" "$reason" >> "$run_records"
  log "FAILED controller=$controller route=$route ordinal=$ordinal attempt=$attempt reason=$reason"
}

record_success()
{
  local controller="$1"
  local route="$2"
  local ordinal="$3"
  local attempt="$4"
  local metrics_file="$5"
  local run_id
  local xypose_file

  run_id="$(basename "$metrics_file" _metrics.csv)"
  xypose_file="$(dirname "$metrics_file")/${run_id}_xypose.csv"
  printf '%s\t%s\t%s\t%s\tcomplete\tok\t%s\t%s\t%s\n' \
    "$controller" "$route" "$ordinal" "$attempt" "$run_id" \
    "$xypose_file" "$metrics_file" >> "$run_records"
  log "COMPLETE controller=$controller route=$route ordinal=$ordinal id=$run_id"
}

declare -A files_before=()

run_one_attempt()
{
  local controller="$1"
  local route="$2"
  local ordinal="$3"
  local attempt="$4"
  local global_attempt="$5"
  local result_dir="$workspace_dir/results/$controller/$route"
  local controller_script="$workspace_dir/run_${controller}_${route}_with_csv.sh"
  local prefix
  local gazebo_log
  local controller_log
  local domain_id=$((120 + global_attempt % 100))
  local partition="final10_${session_id}_${global_attempt}_$$"
  local start_seconds
  local elapsed
  local next_progress=20
  local metrics_file=""
  local xypose_file
  local candidate

  prefix="$(printf '%03d' "$global_attempt")_${controller}_${route}_run${ordinal}_attempt${attempt}"
  gazebo_log="$log_dir/${prefix}_gazebo.log"
  controller_log="$log_dir/${prefix}_controller.log"

  mkdir -p "$result_dir"
  if [[ ! -x "$controller_script" ]]; then
    record_failure "$controller" "$route" "$ordinal" "$attempt" "missing_controller_script"
    return 1
  fi

  clean_runtime_processes
  files_before=()
  for candidate in "$result_dir"/tmp*_xypose.csv "$result_dir"/tmp*_metrics.csv; do
    [[ -e "$candidate" ]] || continue
    files_before["$candidate"]=1
  done

  log "START controller=$controller route=$route ordinal=$ordinal/10 attempt=$attempt domain=$domain_id"
  setsid env \
    ROS_DOMAIN_ID="$domain_id" \
    IGN_PARTITION="$partition" \
    DISPLAY= \
    WAYLAND_DISPLAY= \
    "$workspace_dir/run_gazebo.sh" > "$gazebo_log" 2>&1 &
  gazebo_pid=$!
  sleep "$gazebo_wait_seconds"
  if ! kill -0 "$gazebo_pid" 2>/dev/null; then
    record_failure "$controller" "$route" "$ordinal" "$attempt" "gazebo_start_failed"
    quarantine_new_files "$result_dir" "$controller" "$route" "$attempt"
    cleanup_current_run
    return 1
  fi

  setsid env \
    ROS_DOMAIN_ID="$domain_id" \
    IGN_PARTITION="$partition" \
    SIM_WAYP_CSV_DIR="$result_dir" \
    SIM_WAYP_FINAL_COLLECTION=1 \
    DISPLAY= \
    WAYLAND_DISPLAY= \
    "$controller_script" > "$controller_log" 2>&1 &
  controller_pid=$!
  start_seconds=$SECONDS

  while ((SECONDS - start_seconds < timeout_seconds)); do
    for candidate in "$result_dir"/tmp*_metrics.csv; do
      [[ -s "$candidate" ]] || continue
      if [[ -z "${files_before[$candidate]+present}" ]]; then
        metrics_file="$candidate"
        break 2
      fi
    done

    if ! kill -0 "$gazebo_pid" 2>/dev/null; then
      record_failure "$controller" "$route" "$ordinal" "$attempt" "gazebo_exited_before_metrics"
      quarantine_new_files "$result_dir" "$controller" "$route" "$attempt"
      cleanup_current_run
      return 1
    fi
    if ! kill -0 "$controller_pid" 2>/dev/null; then
      record_failure "$controller" "$route" "$ordinal" "$attempt" "controller_exited_before_metrics"
      quarantine_new_files "$result_dir" "$controller" "$route" "$attempt"
      cleanup_current_run
      return 1
    fi

    elapsed=$((SECONDS - start_seconds))
    if ((elapsed >= next_progress)); then
      log "PROGRESS controller=$controller route=$route ordinal=$ordinal elapsed=${elapsed}s"
      next_progress=$((next_progress + 20))
    fi
    sleep 1
  done

  if [[ -z "$metrics_file" ]]; then
    record_failure "$controller" "$route" "$ordinal" "$attempt" "metrics_timeout_${timeout_seconds}s"
    quarantine_new_files "$result_dir" "$controller" "$route" "$attempt"
    cleanup_current_run
    return 1
  fi

  sleep "$post_metrics_wait_seconds"
  xypose_file="${metrics_file%_metrics.csv}_xypose.csv"
  if ! csv_pair_is_valid "$metrics_file" "$xypose_file"; then
    record_failure "$controller" "$route" "$ordinal" "$attempt" "invalid_csv_pair"
    quarantine_new_files "$result_dir" "$controller" "$route" "$attempt"
    cleanup_current_run
    return 1
  fi

  record_success "$controller" "$route" "$ordinal" "$attempt" "$metrics_file"
  cleanup_current_run
  return 0
}

write_final_report()
{
  local controller
  local route
  local folder
  local count
  local total=0
  local ready=true
  local original_files_unchanged=false

  if sha256sum --quiet -c "$baseline_hashes"; then
    original_files_unchanged=true
  fi

  {
    printf 'Final 10-run collection report\n'
    printf 'Generated: %(%Y-%m-%d %H:%M:%S)T\n' -1
    printf 'Target per controller-route pair: %d\n\n' "$target_runs"
    printf 'controller,route,complete_runs,target_ready\n'
    for controller in "${controllers[@]}"; do
      for route in "${routes[@]}"; do
        folder="$workspace_dir/results/$controller/$route"
        count="$(complete_count "$folder")"
        total=$((total + count))
        if ((count == target_runs)); then
          printf '%s,%s,%d,true\n' "$controller" "$route" "$count"
        else
          printf '%s,%s,%d,false\n' "$controller" "$route" "$count"
          ready=false
        fi
      done
    done
    printf '\nTotal complete runs: %d\n' "$total"
    printf 'All pairs ready: %s\n' "$ready"
    printf 'Original 27 run files unchanged: %s\n' "$original_files_unchanged"
    printf 'Session logs: %s\n' "$log_dir"
    printf 'Run records: %s\n' "$run_records"
  } > "$final_report"
}

log "Final collection started: target=$target_runs existing_target=3 expected_new=63"
global_attempt=0
collection_failed=false

for controller in "${controllers[@]}"; do
  for route in "${routes[@]}"; do
    result_dir="$workspace_dir/results/$controller/$route"
    mkdir -p "$result_dir"
    pair_attempt=0
    current="$(complete_count "$result_dir")"
    log "PAIR controller=$controller route=$route current=$current target=$target_runs"

    while ((current < target_runs && pair_attempt < max_new_attempts_per_pair)); do
      pair_attempt=$((pair_attempt + 1))
      global_attempt=$((global_attempt + 1))
      ordinal=$((current + 1))
      run_one_attempt "$controller" "$route" "$ordinal" "$pair_attempt" "$global_attempt" || true
      current="$(complete_count "$result_dir")"
      log "COUNT controller=$controller route=$route complete=$current/$target_runs"
    done

    if ((current != target_runs)); then
      collection_failed=true
      log "PAIR_INCOMPLETE controller=$controller route=$route complete=$current target=$target_runs"
    else
      log "PAIR_READY controller=$controller route=$route complete=$current"
    fi
  done
done

write_final_report
log "Collection finished. Report: $final_report"

if [[ "$collection_failed" == true ]]; then
  exit 1
fi
