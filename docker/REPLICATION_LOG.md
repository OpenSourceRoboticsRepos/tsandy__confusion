---
venue: RAL
year: 2019
repo: tsandy__confusion
url: https://bitbucket.org/tsandy/confusion
commit: aab6a87
paper: "ConFusion: Sensor Fusion for Complex Robotic Systems Using Nonlinear Optimization"
languages: C++, C, MATLAB (log plotting only)
ros: ROS 1 Melodic
upstream_docker: "none (bitbucket-pipelines.yml uses a private Docker Hub image on Kinetic)"
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.bash, docker/run_tests.bash, docker/analyze.py, docker/fix_bag.py, docker/make_config.py, docker/patch_timing.py
base_image: osrf/ros:melodic-desktop-full
gpu_required: "no"
data: bundled (example/vi_test.bag, 2.9 MB, 19 s of IMU + AprilTag corner detections)
demo: "9 gtest binaries, then the AprilTag+IMU TagTracker MHE on vi_test.bag (headless, no rviz) for windows of 5/2/10/20/40 states, /trigger_batch batch problem over all marginalized states, MHE-vs-batch and runtime evaluation"
run_command: "docker build --progress=plain -t osrr/tsandy__confusion:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 --name osrr_confusion -v $PWD/results:/results osrr/tsandy__confusion:demo"
result: partial
result_detail: "gtest 38/38 cases passed (9 binaries); TagTracker 177 MHE updates for each window size, batch over 176 states, 0 dropped states, 0 solver failures; tag-corner residual RMS 1.16-1.23 (normalized); camera-pose RMS vs batch: filtered 12.4-12.7 mm, smoothed MHE 11.7 mm (window 2) down to 7.0 mm (window 40); update time 6/13/34/53/89 ms mean for windows 2/5/10/20/40 (load avg 8-16); needed two fixes to the bundled example's data/config"
fixes: "bag /tags corners are TL,TR,BL,BR but TagMeas expects cyclic order: reorder corners 0,1,3,2 (docker/fix_bag.py); shipped config activates the 2019 T_c_i (250619 rig) but the bag is from 2018-02-15: use the commented 150218 calibration (docker/make_config.py); bag topics remapped /imu->/imu0 and /camera/camera_info->/cam0/camera_info; added a [timing] print to the container copy of TagTrackerRos.h (docker/patch_timing.py)"
image_size: 2.83 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-07"
---

## Summary

ConFusion is a C++ library on top of Ceres for moving-horizon estimation (MHE) with marginalization, plus a batch solver for the same problem. It builds with catkin on ROS Melodic without changes to the source: Ceres 1.13.0, Eigen 3.3.4 and OpenCV 3.2 from apt.

- **Unit tests:** all 9 gtest binaries pass (38 test cases).
- **Example as shipped:** the bundled visual-inertial AprilTag tracker diverges on the bundled bag (residuals of hundreds of sigma, IMU trajectory of about 1.1 km in 19 s). There are two mismatches between the bag and the code or config:
  - The tag-corner order in the bag does not match the order the code expects.
  - The active camera-IMU extrinsic in the config belongs to a 2019 rig, but the bag was recorded in February 2018.
- **Example after the fixes:** both are corrected inside the Docker files only. With them, the tracker runs consistently: normalized tag-corner residual RMS is about 1.2, and the batch-calibrated T_c_i stays within about 2 cm of the prior.
- **Evaluation:** the demo sweeps the MHE window size and compares MHE to batch. It reproduces the paper's qualitative points: larger windows bring the MHE closer to the batch solution, and update time grows roughly linearly with the number of states in the window while staying real-time.

## Repository

- `include/confusion`, `src/`: `ConFusor` (MHE: measurement assignment, marginalization prior, optimize) and `BatchFusor`. Also the measurement manager, the prior constraint and cost, and the models: IMU chain, tag, pose, position.
- `modules/`: AprilTag (with the C AprilTag library), IMU and external-reference-tracking modules.
- `example/`: `ImuState` and `TagTrackerRos`, the node `tag_tracker_node`, `tagtracker_config.cfg` (boost INFO format, read from a fixed path inside the package), `vi_test.bag` and an rviz config.
- `test/`: gtests (catkin `catkin_add_gtest`).
- `matlab/`: log readers and plotting.

The standalone (non-catkin) build needs `CMakeLists.txt.in` for googletest. That file is git-ignored and missing, so the catkin build is the only working path. No upstream Dockerfile exists; the pipeline references a private image.

## Steps

1. **Read the repo.** The docs say it is tested on Kinetic and Melodic. I chose `osrf/ros:melodic-desktop-full` (already local) and added `libceres-dev` (1.13). `catkin_make -DCMAKE_BUILD_TYPE=Release -j3` and `catkin_make tests -j3` built without errors in about 1 min. The first image build failed only at the final `chmod docker/*.bash` because the scripts were not written yet; the rebuild was cached.
2. **Bag check.** `rosbag info`: topics are `/imu`, `/camera/camera_info` and `/tags` (type `adrl_tag_detector/TagArray`, with the same md5 as `confusion/TagArray`; roscpp accepts it). There are no images, so the tracker uses the pre-detected tag corners. The config expects `/imu0` and `/cam0/camera_info`, so I remapped them in `rosbag play`.
3. **First run (shipped config, original bag), window 5.** It ran (177 updates, batch over 176 states), but everything was inconsistent:
   - Weighted tag-corner residuals of about 260 on the very first state (`UR ... 263.68 -33.84 -222.89 -38.08 ...`).
   - Batch T_c_i moved to `t: [-0.010,0.111,-0.131]`.
   - MHE vs batch differed by 0.8 m.
4. **Diagnosis.**
   - **Corner order.** `msg/TagMsg.msg` and the bag order corners TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT. The bag data confirms this: (442,87), (554,89), (434,164), (562,169). But `apriltag_utils.cpp` defines the tag model as `(-s,-s),(s,-s),(s,s),(-s,s)`, a cyclic order, which is also what the built-in detector's `det.p[i]` produces. I added `docker/fix_bag.py`, which swaps corners 2 and 3 in a copy of the bag. After the swap, the first-state residuals drop to about 0.1, but the estimate still drifts (RMS 65).
   - **Extrinsic.** The active `T_c_i` block is labelled "250619 rig with cabled aligned in ar backpack". Bag stamps are 1518723706, i.e. 2018-02-15, and the config has a commented "150218 vi cal from STA" block. `docker/make_config.py` selects that block.
   - **Results of the 2x2 check at window 5:**

     | Corner fix | T_c_i | Tag residual RMS | Smoothed MHE vs batch (IMU position) |
     |---|---|---|---|
     | yes | 150218 | 1.16 | 25 mm |
     | yes | shipped | 68.5 | 1.75 m |
     | no | 150218 | 150 | 0.32 m |
     | no | shipped | diverged | diverged |

     Both fixes are needed.
5. **Runtime.** Upstream computes `t_iter` per update but never prints it. `docker/patch_timing.py` patches the copy of `TagTrackerRos.h` inside the image to print `[timing] states=N t_update=...`. The tracked file is untouched.
6. **Evaluation (`docker/analyze.py`).** It parses `data/tagtracker_log.txt`, which holds the window states, static parameters and residuals of every MHE update plus the final batch block. It compares three estimates:
   - **filtered:** the newest state of each window, i.e. the online estimate;
   - **smoothed MHE:** each state's last value before it is marginalized;
   - **batch:** the `BatchFusor` solution.

   The batch re-estimates T_c_i (it moves about 2.3 cm), so IMU poses carry a lever-arm offset. The comparison is therefore also done on camera poses, each estimate using its own T_c_i.
7. **Full demo.** Windows 5, 2, 10, 20 and 40, real-time bag playback (22.7 s per run). The whole demo takes about 3 min.

## Result

Final run of the default command. Host load average was 8.4 at the start and 16.1 at the end (other jobs on a busy 16-core host). The container was capped with `--cpus=3`.

```
[demo] Ceres 1.13.0+dfsg0-2, Eigen 3.3.4-4, OpenCV 3.2.0+dfsg-4ubuntu0.1, ROS melodic
[tests] SUMMARY: 38 test cases passed; failing binaries: 0
[fix_bag] reordered corners (0,1,3,2) in 179 /tags messages -> /tmp/vi_test_fixed.bag
[demo]   Starting a batch calibration run for 176 states
[demo]   Building a batch problem consisting of 176 states and 12 static parameters
[demo]   T_c_i --- t: [0.016192,0.001578,-0.020769]; q: [0.503891,0.508077,-0.489214,0.498620]
[eval] bs=5: 177 MHE updates (173 at full window of 5 states), batch over 176 states; t_update mean 12.7 ms / p95 19.6 ms / max 25.3 ms; dropped-state warnings 0; solver failures 0
[eval] bs=5: weighted residual RMS  tag corners MHE 1.159 / batch 1.333 ; IMU MHE 0.127 / batch 0.461
[eval] bs=5: batch trajectory 5.94 m over 18.6 s
[eval] bs=40: mhe_smoothed_cam_vs_batch  n=176  pos RMS 7.0 mm (max 12.9)  rot RMS 0.31 deg (max 0.64)
[summary] IMU/cam = position RMS [mm] vs the batch solution of IMU poses / camera poses (each with its own T_c_i)
[summary]   win  updates  tmean_ms   tp95_ms   tmax_ms filt-batch IMU  mhe-batch IMU filt-batch cam  mhe-batch cam   tagRMS
[summary]     5      177      12.7      19.6      25.3           26.4           25.0           12.4            9.5    1.159
[summary]     2      176       6.2      10.1      15.0           26.5           26.0           12.7           11.7    1.190
[summary]    10      177      33.5      48.0      66.5           26.7           24.9           12.6            9.1    1.197
[summary]    20      177      53.0      68.0      88.4           26.9           24.2           12.7            8.6    1.230
[summary]    40      177      88.6     117.0     140.0           26.7           23.1           12.5            7.0    1.220
[demo] RESULT: PASS
```

An earlier identical run at host load 3.2 to 8.6 gave mean update times of 4.3, 8.5, 20.2, 53.7 and 86.4 ms for windows 2, 5, 10, 20 and 40. The accuracy numbers were the same.

The per-window-size timing in that run, for the window-40 sweep, rises from about 1 ms with 1 state to 9 ms (3 states), 38 ms (10), 69 ms (20), 80 ms (30) and 94 ms (40). That is roughly linear in the number of states, as expected for a banded MHE problem. The estimator rate is about 9.5 Hz (one state per tag frame), so windows up to about 20 states keep up in real time. No "Had to marginalize N states" warnings occurred, even at window 40, because the solver-overrun callback cuts iterations when a new tag measurement arrives.

Camera-pose agreement with the batch smoother:
- The filtered estimate is about 12.5 mm and 0.5 deg RMS from the batch, whatever the window size.
- The smoothed MHE estimate gets closer to the batch as the window grows: 11.7, 9.5, 9.1, 8.6 and 7.0 mm for windows 2, 5, 10, 20 and 40.

This is the expected MHE-to-batch convergence. The normalized tag-corner residual RMS is about 1.2 for the MHE and 1.33 for the batch (which also frees T_c_i), so the tracker is consistent with the 2 px corner noise model.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tsandy__confusion.git
cd tsandy__confusion
docker build --progress=plain -t osrr/tsandy__confusion:demo .
mkdir -p results
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 --name osrr_confusion \
    -v "$PWD/results:/results" osrr/tsandy__confusion:demo
# about 3 min; per-window logs, tagtracker_log.txt and metrics.json in results/bs_<N>/
# options: -e BATCH_SIZES="5 10" -e RUN_TESTS=0 -e PLAY_RATE=1.0
# upstream-as-shipped behaviour (diverges):
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 -e TCI=shipped -e FIX_CORNERS=0 \
    -e BATCH_SIZES=5 -e RUN_TESTS=0 osrr/tsandy__confusion:demo
# unit tests only:
docker run --rm osrr/tsandy__confusion:demo /confusion_docker/run_tests.bash
```

The ROS master runs inside the container on port 11300+ROS_DOMAIN_ID (11642). No GPU or display is needed.

## Limitations / notes

- **Paper experiments not reproduced.** The paper's legged-robot and mobile-manipulator experiments use robot data that is not public (not in the repo or on the docs site), so they are not reproduced. The comparison above is qualitative and uses the bundled 19 s handheld visual-inertial tag sequence. On it, the paper's claims hold: online MHE with marginalization stays consistent, approaches the batch solution as the window grows, and has real-time update costs growing with window size; the batch problem also does extrinsic calibration.
- **Fixes are to the example only.** The two bag/config fixes affect only the example; the library itself was not modified. Upstream's own runs presumably used a different detector output or config. With the shipped files, the example diverges.
- **Timings depend on host load.** The host was busy (load 3 to 16). Timings include measurement assignment, marginalization and optimization per update. `numThreads` is 2 (config) and the container is limited to 3 CPUs.
- **Batch is not ground truth.** The bag has no motion-capture data, so the batch solution is the reference rather than ground truth.
- **Unused bag messages.** `/tags` messages arrive as `adrl_tag_detector/TagArray`, which roscpp accepts because the md5 matches. The `/visualization_image` and `/detector_image` publishers stay idle because the bag has no images.

## Reviewer note (result changed from success to partial)

The library, its unit tests and the bundled AprilTag + IMU example run, and the MHE behaves as described
(smoothed estimates approach the batch solution as the window grows; update time scales with the window).
However, the paper's experiments (the legged robot and the mobile manipulator) use robot data that is not public,
so none of the paper's reported numbers could be compared; the example also needed two fixes before it
converged. The framework works, but the paper's quantitative claims are not checked.
