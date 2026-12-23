#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"

PYTHON="${PYTHON:-python3}"
CXX="${CXX:-g++}"
"$PYTHON" build_sketch_checks.py

sf8_test_dir=$(mktemp -d)
trap 'rm -rf "$sf8_test_dir"' EXIT
common_flags=(-std=c++11 -Wall -Wextra -Werror -O2)

"$CXX" "${common_flags[@]}" adaptive_observer_test.cpp -o "$sf8_test_dir/adaptive_observer_test"
"$sf8_test_dir/adaptive_observer_test"
"$CXX" "${common_flags[@]}" adaptive_control_test.cpp -o "$sf8_test_dir/adaptive_control_test"
"$sf8_test_dir/adaptive_control_test"
"$CXX" "${common_flags[@]}" adaptive_failover_test.cpp -o "$sf8_test_dir/adaptive_failover_test"
"$sf8_test_dir/adaptive_failover_test"
"$CXX" "${common_flags[@]}" sos_button_test.cpp -o "$sf8_test_dir/sos_button_test"
"$sf8_test_dir/sos_button_test"
"$CXX" "${common_flags[@]}" dashboard_test.cpp -o "$sf8_test_dir/dashboard_test"
"$sf8_test_dir/dashboard_test"
"$CXX" "${common_flags[@]}" tests.cpp -o "$sf8_test_dir/tests"
"$sf8_test_dir/tests"
"$CXX" "${common_flags[@]}" integration.cpp -o "$sf8_test_dir/integration"
"$sf8_test_dir/integration"
"$CXX" "${common_flags[@]}" regression.cpp -o "$sf8_test_dir/regression"
"$sf8_test_dir/regression"
"$CXX" "${common_flags[@]}" kpi_sos_state_test.cpp -o "$sf8_test_dir/kpi_sos_state_test"
"$sf8_test_dir/kpi_sos_state_test"

"$CXX" "${common_flags[@]}" relay_sos_observer_test.cpp -o "$sf8_test_dir/relay_sos_observer_test"
"$sf8_test_dir/relay_sos_observer_test"
"$CXX" "${common_flags[@]}" relay_dispatch_test.cpp -o "$sf8_test_dir/relay_dispatch_test"
"$sf8_test_dir/relay_dispatch_test"
for enabled in 0 1; do
  "$CXX" "${common_flags[@]}" -DSAFE_FISHER_RELAY_SOS_OBSERVER=$enabled relay_protocol_trace.cpp -o "$sf8_test_dir/trace_$enabled"
  for blocked in 0 1; do
    "$sf8_test_dir/trace_$enabled" "$blocked" > "$sf8_test_dir/trace_${enabled}_${blocked}.txt"
  done
done
for blocked in 0 1; do
  cmp "$sf8_test_dir/trace_0_${blocked}.txt" "$sf8_test_dir/trace_1_${blocked}.txt"
done
printf 'Observer ON/OFF radio bytes + simulated launch times: identical (HOST ONLY)\n'
