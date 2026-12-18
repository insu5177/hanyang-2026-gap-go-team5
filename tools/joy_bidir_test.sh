#!/usr/bin/env bash
set -eo pipefail
log_dir="${1:-}"
if [[ -n "$log_dir" && "$log_dir" != /* ]]; then
  log_dir="$PWD/$log_dir"
fi
steering_args=(--servo-center 0.4554 --servo-span 0.30)
if [[ -n "${STEERING_CONFIG:-}" ]]; then
  steering_config="$STEERING_CONFIG"
  if [[ "$steering_config" != /* ]]; then
    steering_config="$PWD/$steering_config"
  fi
  steering_args=(--steering-config "$steering_config")
fi
cd "$(dirname "$0")/.."
log_dir="${log_dir:-results/vesc_2026-11-30}"
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p "$log_dir"
run="$log_dir/bidir_start32_steer_blend64_$(date +%Y%m%d_%H%M%S_%N)"
python3 -u tools/joy_vesc_test.py --current --symmetric-current \
  --coast-direction-change --direction-brake-current 3 --forward-start-current 32 --max-current 32 \
  --min-running-current 14 --running-max-current 16 \
  --current-rise-rate 160 --continue-after-startup-timeout \
  --independent-steering --dpad-steer-axis 6 --blend-running-current --alternate-steer-axis 3 \
  "${steering_args[@]}" --log-csv "$run.csv" 2>&1 | tee "$run.log"
