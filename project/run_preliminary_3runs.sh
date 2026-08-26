#!/usr/bin/env bash
set -uo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
log_dir="$workspace_dir/test_logs/preliminary_3runs"
test_output_root="$workspace_dir/test_runs/preliminary_3runs"
summary_file="$test_output_root/preliminary_summary.csv"
report_file="$test_output_root/preliminary_run_report.txt"
run_records="$log_dir/run_records.tsv"
master_log="$log_dir/preliminary_3runs.log"
summary_tmp="$log_dir/preliminary_summary.$$.csv"
report_tmp="$log_dir/preliminary_run_report.$$.txt"

readonly runs_per_pair=3
readonly timeout_seconds=240
readonly gazebo_wait_seconds=8
readonly post_metrics_wait_seconds=2

controllers=(follow_the_carrot pure_pursuit stanley)
routes=(easy medium hard)

mkdir -p "$log_dir" "$test_output_root"
: > "$master_log"
printf 'controller\troute\tattempt\tstatus\treason\trun_file_id\txypose_file\tmetrics_file\n' > "$run_records"
printf '%s\n' \
  'controller,route,run_file_id,avg_lat_distance,max_lat_distance,completion_time,mean_speed,mean_abs_steering,xypose_file,metrics_file' \
  > "$summary_tmp"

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
  local signal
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
trap on_exit EXIT INT TERM

record_failure()
{
  local controller="$1"
  local route="$2"
  local attempt="$3"
  local reason="$4"
  printf '%s\t%s\t%s\tfailed\t%s\t\t\t\n' \
    "$controller" "$route" "$attempt" "$reason" >> "$run_records"
  log "FAILED controller=$controller route=$route attempt=$attempt reason=$reason"
}

record_complete_run()
{
  local controller="$1"
  local route="$2"
  local attempt="$3"
  local metrics_file="$4"
  local run_file_id
  local xypose_file
  local avg_lat_distance
  local max_lat_distance
  local completion_time
  local mean_speed
  local mean_abs_steering
  local samples

  run_file_id="$(basename "$metrics_file" _metrics.csv)"
  xypose_file="$(dirname "$metrics_file")/${run_file_id}_xypose.csv"
  if [[ ! -s "$xypose_file" ]]; then
    record_failure "$controller" "$route" "$attempt" "missing_xypose_for_$run_file_id"
    return 1
  fi

  avg_lat_distance=$(awk -F, '$1 == "AVG_LAT_DISTANCE" {print $2; exit}' "$metrics_file")
  max_lat_distance=$(awk -F, '$1 == "MAX_LAT_DISTANCE" {print $2; exit}' "$metrics_file")
  read -r completion_time mean_speed mean_abs_steering samples < <(
    awk -F, '
      NR > 1 {
        completion = $3 + 0.0
        speed_sum += $5 + 0.0
        steering = $4 + 0.0
        if (steering < 0.0) steering = -steering
        steering_sum += steering
        samples += 1
      }
      END {
        if (samples > 0) {
          printf "%.6f %.6f %.6f %d\n", completion, speed_sum / samples, steering_sum / samples, samples
        }
      }
    ' "$xypose_file"
  )

  if [[ ! "$avg_lat_distance" =~ ^-?[0-9]+([.][0-9]+)?$ ||
        ! "$max_lat_distance" =~ ^-?[0-9]+([.][0-9]+)?$ ||
        -z "${completion_time:-}" || "${samples:-0}" -le 0 ]]; then
    record_failure "$controller" "$route" "$attempt" "invalid_csv_values_$run_file_id"
    return 1
  fi

  printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
    "$controller" "$route" "$run_file_id" \
    "$avg_lat_distance" "$max_lat_distance" "$completion_time" \
    "$mean_speed" "$mean_abs_steering" "$xypose_file" "$metrics_file" \
    >> "$summary_tmp"
  printf '%s\t%s\t%s\tcomplete\tok\t%s\t%s\t%s\n' \
    "$controller" "$route" "$attempt" "$run_file_id" \
    "$xypose_file" "$metrics_file" >> "$run_records"
  log "COMPLETE controller=$controller route=$route attempt=$attempt id=$run_file_id samples=$samples"
}

run_one_attempt()
{
  local controller="$1"
  local route="$2"
  local attempt="$3"
  local global_index="$4"
  local result_dir="$test_output_root/csv/$controller/$route"
  local controller_script="$workspace_dir/run_${controller}_${route}_with_csv.sh"
  local gazebo_log="$log_dir/$(printf '%02d' "$global_index")_${controller}_${route}_run${attempt}_gazebo.log"
  local controller_log="$log_dir/$(printf '%02d' "$global_index")_${controller}_${route}_run${attempt}_controller.log"
  local domain_id=$((120 + global_index))
  local partition="preliminary_${global_index}_$$"
  local start_seconds
  local elapsed
  local next_progress=20
  local metrics_file=""
  local candidate
  local -A metrics_before=()

  mkdir -p "$result_dir"
  if [[ ! -x "$controller_script" ]]; then
    record_failure "$controller" "$route" "$attempt" "missing_controller_script"
    return
  fi

  clean_runtime_processes
  for candidate in "$result_dir"/tmp*_metrics.csv; do
    [[ -e "$candidate" ]] || continue
    metrics_before["$candidate"]=1
  done

  log "START $global_index/27 controller=$controller route=$route attempt=$attempt domain=$domain_id"
  setsid env \
    ROS_DOMAIN_ID="$domain_id" \
    IGN_PARTITION="$partition" \
    DISPLAY= \
    WAYLAND_DISPLAY= \
    "$workspace_dir/run_gazebo.sh" > "$gazebo_log" 2>&1 &
  gazebo_pid=$!
  sleep "$gazebo_wait_seconds"
  if ! kill -0 "$gazebo_pid" 2>/dev/null; then
    record_failure "$controller" "$route" "$attempt" "gazebo_start_failed"
    cleanup_current_run
    return
  fi

  setsid env \
    ROS_DOMAIN_ID="$domain_id" \
    IGN_PARTITION="$partition" \
    SIM_WAYP_CSV_DIR="$result_dir" \
    DISPLAY= \
    WAYLAND_DISPLAY= \
    "$controller_script" > "$controller_log" 2>&1 &
  controller_pid=$!
  start_seconds=$SECONDS

  while ((SECONDS - start_seconds < timeout_seconds)); do
    for candidate in "$result_dir"/tmp*_metrics.csv; do
      [[ -s "$candidate" ]] || continue
      if [[ -z "${metrics_before[$candidate]+present}" ]]; then
        metrics_file="$candidate"
        break 2
      fi
    done

    if ! kill -0 "$gazebo_pid" 2>/dev/null; then
      record_failure "$controller" "$route" "$attempt" "gazebo_exited_before_metrics"
      cleanup_current_run
      return
    fi
    if ! kill -0 "$controller_pid" 2>/dev/null; then
      record_failure "$controller" "$route" "$attempt" "controller_exited_before_metrics"
      cleanup_current_run
      return
    fi

    elapsed=$((SECONDS - start_seconds))
    if ((elapsed >= next_progress)); then
      log "PROGRESS controller=$controller route=$route attempt=$attempt elapsed=${elapsed}s"
      next_progress=$((next_progress + 20))
    fi
    sleep 2
  done

  if [[ -z "$metrics_file" ]]; then
    record_failure "$controller" "$route" "$attempt" "timeout_${timeout_seconds}s"
    cleanup_current_run
    return
  fi

  log "Metrics detected: $metrics_file; waiting ${post_metrics_wait_seconds}s"
  sleep "$post_metrics_wait_seconds"
  record_complete_run "$controller" "$route" "$attempt" "$metrics_file" || true
  cleanup_current_run
}

create_report()
{
  local total_complete
  local total_failed
  local controller
  local route
  local complete
  local missing
  local means

  total_complete=$(( $(wc -l < "$summary_tmp") - 1 ))
  total_failed=$((27 - total_complete))

  {
    echo "Preliminary 3-run verification report"
    printf 'Generated: %(%Y-%m-%d %H:%M:%S)T\n' -1
    echo "Expected attempts: 27"
    echo "Complete runs: $total_complete"
    echo "Missing/incomplete runs: $total_failed"
    echo
    echo "Per controller-route pair:"
    for controller in "${controllers[@]}"; do
      for route in "${routes[@]}"; do
        complete=$(awk -F, -v c="$controller" -v r="$route" '
          NR > 1 && $1 == c && $2 == r {count += 1}
          END {print count + 0}
        ' "$summary_tmp")
        missing=$((runs_per_pair - complete))
        means=$(awk -F, -v c="$controller" -v r="$route" '
          NR > 1 && $1 == c && $2 == r {
            avg_sum += $4
            max_sum += $5
            count += 1
          }
          END {
            if (count > 0) printf "%.6f %.6f", avg_sum / count, max_sum / count
            else printf "NA NA"
          }
        ' "$summary_tmp")
        printf '%-18s %-6s complete=%d/3 missing=%d mean_AVG_LAT_DISTANCE=%s mean_MAX_LAT_DISTANCE=%s\n' \
          "$controller" "$route" "$complete" "$missing" ${means}
      done
    done
    echo
    echo "Incomplete attempts:"
    if ((total_failed == 0)); then
      echo "None"
    else
      awk -F '\t' 'NR > 1 && $4 != "complete" {
        printf "%s/%s run %s: %s\n", $1, $2, $3, $5
      }' "$run_records"
    fi
  } > "$report_tmp"

  mv "$summary_tmp" "$summary_file"
  mv "$report_tmp" "$report_file"
  log "Finished: complete=$total_complete failed=$total_failed"
  log "Summary: $summary_file"
  log "Report: $report_file"
}

log "Beginning preliminary dataset: 3 controllers x 3 routes x 3 runs"
global_index=0
for controller in "${controllers[@]}"; do
  for route in "${routes[@]}"; do
    for attempt in $(seq 1 "$runs_per_pair"); do
      global_index=$((global_index + 1))
      run_one_attempt "$controller" "$route" "$attempt" "$global_index"
    done
  done
done

create_report
trap - EXIT INT TERM
cleanup_current_run
