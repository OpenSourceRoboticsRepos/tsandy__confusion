#!/bin/bash
# Run the ConFusion gtest unit tests that catkin built (devel/lib/confusion/*Test*).
source /catkin_ws/devel/setup.bash
cd /catkin_ws/devel/lib/confusion || exit 1
total=0; failed=0; summary=""
for t in parameterization_test measurementManagerTest ImuChainTest ConFusorTest PriorCostTest \
         marginalizationTest distancesTest rotationUtilsTest static_parameter_random_walk_process_tester; do
  [ -x "./$t" ] || { echo "[tests] missing $t"; failed=$((failed+1)); continue; }
  out=$(./$t 2>&1); rc=$?
  echo "$out" | grep -E "^\[  (PASSED|FAILED) |^\[==========\] [0-9]+ tests" | tail -3 | sed "s/^/[tests] $t: /"
  n=$(echo "$out" | grep -oE "^\[  PASSED  \] [0-9]+" | grep -oE "[0-9]+$"); n=${n:-0}
  total=$((total+n))
  if [ $rc -ne 0 ]; then failed=$((failed+1)); summary="$summary $t"; echo "$out" | grep -E "FAILED|Failure" | head -10; fi
done
echo "[tests] SUMMARY: $total test cases passed; failing binaries: ${failed}${summary:+ (${summary# })}"
[ $failed -eq 0 ]
