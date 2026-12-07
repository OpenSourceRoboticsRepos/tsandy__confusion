#!/bin/bash
# Headless ConFusion demo: unit tests + TagTracker (AprilTag + IMU MHE) on example/vi_test.bag,
# swept over MHE window sizes, each run followed by a batch problem over all marginalized states.
source /catkin_ws/devel/setup.bash
PKG=/catkin_ws/src/confusion
CFG=$PKG/example/tagtracker_config.cfg
OUT=${OUT:-/results}
BATCH_SIZES=${BATCH_SIZES:-"5 2 10 20 40"}
PLAY_RATE=${PLAY_RATE:-1.0}
RUN_TESTS=${RUN_TESTS:-1}
TCI=${TCI:-150218}              # camera-IMU extrinsic: shipped (250619 rig) | 150218 | 050119
FIX_CORNERS=${FIX_CORNERS:-1}   # 1: reorder bag tag corners to ConFusion's cyclic convention (see fix_bag.py)
DOMAIN=${ROS_DOMAIN_ID:-0}
PORT=${ROS_MASTER_PORT:-$((11300+DOMAIN))}
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost
mkdir -p $OUT
echo "[demo] host load at start: $(cat /proc/loadavg)"
echo "[demo] Ceres $(dpkg-query -W -f='${Version}' libceres-dev), Eigen $(dpkg-query -W -f='${Version}' libeigen3-dev), OpenCV $(dpkg-query -W -f='${Version}' libopencv-dev), ROS $ROS_DISTRO"

tests_ok=1
if [ "$RUN_TESTS" = "1" ]; then
  /confusion_docker/run_tests.bash 2>&1 | tee $OUT/unit_tests.log
  [ ${PIPESTATUS[0]} -eq 0 ] || tests_ok=0
fi

roscore -p $PORT > $OUT/roscore.log 2>&1 &
RC=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

BAG=$PKG/example/vi_test.bag
if [ "$FIX_CORNERS" = "1" ]; then
  python /confusion_docker/fix_bag.py $BAG /tmp/vi_test_fixed.bag && BAG=/tmp/vi_test_fixed.bag
fi
echo "[demo] bag: $BAG"
runs_ok=1
for BS in $BATCH_SIZES; do
  D=$OUT/bs_$BS; mkdir -p $D
  python /confusion_docker/make_config.py /confusion_default_config.cfg $CFG --batchSize $BS --tci $TCI
  rm -f $PKG/data/tagtracker_log.txt
  echo "[demo] === MHE window batchSize=$BS ==="
  stdbuf -oL rosrun confusion tag_tracker_node > $D/node.log 2>&1 &
  NODE=$!
  for i in $(seq 1 30); do grep -q "Initialization complete" $D/node.log && break; sleep 1; done
  sleep 2
  t0=$(date +%s.%N)
  rosbag play -q -r $PLAY_RATE $BAG /imu:=/imu0 /camera/camera_info:=/cam0/camera_info > $D/rosbag.log 2>&1
  sleep 3
  echo "[demo] bag played in $(python -c "print('%.1f' % ($(date +%s.%N)-$t0))") s; triggering batch problem"
  rostopic pub -1 /trigger_batch std_msgs/Empty "{}" > /dev/null 2>&1
  for i in $(seq 1 120); do grep -q "Starting tracking" $D/node.log && break; sleep 1; done
  sleep 1
  kill -INT $NODE; wait $NODE 2>/dev/null
  cp $PKG/data/tagtracker_log.txt $D/ 2>/dev/null
  grep -A3 "Starting a batch" $D/node.log | head -2 | sed "s/^/[demo]   /"
  grep -E "T_c_i|t_c_i|q_c_i" -A2 $D/node.log | head -12 | sed "s/^/[demo]   /"
  python /confusion_docker/analyze.py $D $BS || runs_ok=0
done
kill -INT $RC; wait $RC 2>/dev/null
python /confusion_docker/analyze.py --summary $OUT $BATCH_SIZES || runs_ok=0
echo "[demo] host load at end: $(cat /proc/loadavg)"
if [ $tests_ok = 1 ] && [ $runs_ok = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL (tests_ok=$tests_ok runs_ok=$runs_ok)"; exit 1; fi
