---
venue: RAL
year: 2025
repo: hku-mars__LAMM
url: https://github.com/hku-mars/LAMM
commit: 58bc87f
paper: Large-Scale Multi-Session Point-Cloud Map Merging
languages: C++ (Python helpers)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/eval_merge.py, docker/fetch_test_data.py, docker/demo_merge.launch, docker/demo_mdet.launch
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded subset of authors' test_data.zip (Google Drive, 10.5 GB) via HTTP range requests: every 4th scan of 3 KITTI00 sessions + 500-scan HeLiPR sample, 1.99 GB compressed / 4.4 GB on disk"
demo: rgb_multi_mapping merges 3 KITTI00 sessions (BTC loop detection + loop filter + GTSAM), ATE vs KITTI00 GT; then bidirectional M-detector on HeLiPR sample
run_command: python3 docker/fetch_test_data.py ./lamm_data --step 4 && docker build --progress=plain -t osrr/hku-mars__lamm:demo . && docker run --rm --name osrr_lamm -e ROS_DOMAIN_ID=215 -v $PWD/lamm_data/test_data:/data osrr/hku-mars__lamm:demo
result: success
result_detail: "KITTI00 3 sessions (1136 scans, 1/4 rate): 196 inter-session loop constraints, merged ATE 2.038 m vs paper 2.040 m (unmerged 255.5 m; authors' own full-rate output 2.695 m); M-detector 500 HeLiPR scans filtered (9.08M -> 8.92M -> 8.88M static points)"
fixes: backward.hpp missing from repo (fetched backward-cpp v1.6); M-detector messages generated before node (missing add_dependencies); stub TBBBuild.cmake/tbb_build(); Ceres 2.1 and Livox-SDK v2.3.0 built from source; GTSAM 4.0.3 from borglab PPA; rviz-free launch copies with required nodes; key-frame thresholds scaled to the subsampling step
image_size: 4.24 GB
build_minutes: 8
work_minutes: 30
date: "2026-12-06"
---

## Summary

LAMM (HKU MARS) merges multiple LiDAR mapping sessions into one map. It uses BTC descriptors for loop detection
within and between sessions, a false-positive loop filter, sub-pose-graph splitting and GTSAM optimisation. A
bidirectional M-detector step removes moving objects. It was built in a ROS Noetic Docker image and run headless, CPU only, on
the authors' own test data. The data was a subset (every 4th scan) of the three KITTI00 sessions, pulled out of the 10.5 GB
Google Drive zip with HTTP range requests. The merged trajectory has an ATE RMSE of **2.038 m** against the
KITTI00 ground truth. The paper's Table II reports **2.040 m** for "LAMM full model" on KITTI00. The M-detector part also ran
on the 500-scan HeLiPR sample.

## Repository

- `btc_test-master/` (catkin package `btc_loop`): `rgb_multi_mapping` (map merging), `load_cloud_show` (viewer), KITTI GT files.
- `M-detector/` (package `m_detector`): `load_cloud_rgb` runs the forward and then the backward pass of the dynamic-object filter.
- `livox_ros_driver/` (v1, needs Livox-SDK): build-time dependency of m_detector only.
- The paper PDF and supplementary are in the repo. There is no Dockerfile and no test script. The README links the test data on Google Drive.
- Requirements: Ubuntu 20.04/Noetic, Eigen 3.3.7, GTSAM 4.0.3, Ceres >= 2.1, GSL, TBB, gcc 9.

## Steps

1. Read the README, CMakeLists files, launch files and `rgb_multi_mapping.cpp`. The node reads `<root>/<s>.txt` (odometry),
   `truth/<s>.txt` (timestamps) and `<s>/<i>.pcd`, then writes `pose_correct/<s>.txt` (merged poses), `multi_graph.txt` and `time.txt`.
2. Data: the Drive file downloads without an account (`drive.usercontent.google.com ... confirm=t`), but it is
   10.5 GB: 3 sessions of about 2.4 GB each, a 2.9 GB `result.pcd`, and a 116 MB HeLiPR part. The server supports Range requests, so I wrote
   `docker/fetch_test_data.py`. It reads the zip64 central directory and fetches single deflated entries. It keeps every
   4th scan per session (renumbered, with matching pose and truth lines, plus `<s>.idx` holding the original indices) and the full
   HeLiPR sample. That is 1637 files, 1.99 GB compressed, about 10 min. The zip also contains the authors' own `pose_correct/` output,
   which I used as a reference.
3. Ground truth: `btc_test-master/gt/kitti_00.txt` has 4540 rows (`x y z qw qx qy qz`), which equals 1455+1439+1646, the
   three sessions in order. The session input poses are drifting LIO odometry, not GT. `docker/eval_merge.py` computes
   the ATE RMSE after one SE(3) Umeyama alignment of all sessions together, the paper's Table II metric.
   On the authors' shipped full-rate output it gives 2.695 m. Per-session odometry ATE is 0.90, 2.01 and 2.23 m.
4. Dockerfile: `ros:noetic-ros-base-focal`, apt deps, GTSAM 4.0.3 from `ppa:borglab/gtsam-release-4.0`, Ceres 2.1.0
   and Livox-SDK v2.3.0 from source, `catkin_make -j3`.
   - First build failed:
     `multi_mapping.h:16:10: fatal error: backward.hpp: No such file or directory` (the header is not in the repo). I fetched
     backward-cpp v1.6 `backward.hpp` into /usr/local/include.
     `types.h:7:10: fatal error: m_detector/Pose6D.h: No such file or directory`: the node has no dependency on message
     generation, so I run `catkin_make m_detector_generate_messages_cpp` first.
   - The `TBBBuild.cmake`/`tbb_build()` include in M-detector's CMakeLists expects a hand-installed TBB source tree.
     I replaced it with a no-op stub, and Debian's libtbb 2020.1 TBBConfig is used.
   - The second build succeeded (catkin about 66 s; about 8 min in total).
5. Demo (`docker/run_demo.sh`): starts a ROS master on port 11515 and uses rviz-free copies of
   `rgb_multi_mapping.launch` / `load_cloud_rgb.launch` with the same parameters and `required="true"`. Because of the
   4x subsampling, `skip_near_num` (100 to 25) and `frame_num_threshold` (50 to 13) are divided by 4, since they
   count key frames (sub_frame_num=1). The script evaluates the ATE and counts inter-session loop constraints from `multi_graph.txt`. It then
   runs M-detector and counts the output scans and points. PASS requires merged ATE < 10 m and < unmerged/10, at least one
   inter-session loop, and every M-detector scan written. The first run passed.

## Result

Host load during the run: load average about 15-22 (other replications in parallel); `uptime` 21.90, 15.10, 11.26 right after.
```
[demo] merge: 3 sessions, subsampling step 4 (skip_near_num=25, frame_num_threshold=13)
0 detect time:27065.1 ms
1 detect time:29771.3 ms
2 detect time:40794.5 ms
gtsam pgo time:225.377 ms
all time:98908.2 ms
[demo] merge: loop constraints added: inter-session 196, intra-session 11
[eval] session 0: 364 poses, odometry-only ATE (own alignment) = 0.901 m
[eval] session 1: 360 poses, odometry-only ATE (own alignment) = 2.012 m
[eval] session 2: 412 poses, odometry-only ATE (own alignment) = 2.229 m
[eval] ATE RMSE unmerged input (sessions in their own frames): 255.532 m
[eval] ATE RMSE LAMM merged (3 sessions, one SE3 alignment): 2.038 m
[demo] mdet: wall time 87 s
[demo] mdet: 500 input scans, 9083535 points; once_save 1000 scans, twice_save 500 scans
[demo] mdet: static map after forward pass 8917697 points, after forward+backward pass 8883686 points
[demo] merge: PASS (ATE 2.0375 m merged vs 255.5316 m unmerged, 196 inter-session loop constraints)
[demo] mdet: PASS (500 scans filtered, static points: forward 8917697, bidirectional 8883686)
[demo] RESULT: PASS
real	3m10.121s
```
Comparison with the paper (Table II, KITTI00): LAMM full model 2.040 m, FAST-LIO2 3.330 m, BTC failed. The replication gives
2.038 m on the authors' 3-session test split at 1/4 scan rate. The authors' shipped full-rate `pose_correct` output
scores 2.695 m with the same evaluation script. The 1/4-rate number is therefore in line with the paper, not better than the method in general.
The paper's input odometry and session split may also differ from the test data. M-detector: the forward pass removed 1.8% of the points
and the backward pass a further 0.4%. There is no point-level GT in the sample, so Table IV (HeLiPR Town01 accuracy) was not reproduced.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__LAMM.git
cd hku-mars__LAMM
python3 docker/fetch_test_data.py ./lamm_data --step 4        # ~1.99 GB via range requests; --step 1 = full 7.5 GB set
docker build --progress=plain -t osrr/hku-mars__lamm:demo .
docker run --rm --name osrr_lamm -e ROS_DOMAIN_ID=215 -v $PWD/lamm_data/test_data:/data osrr/hku-mars__lamm:demo
# one part only: -e DEMO_PARTS=merge   or   -e DEMO_PARTS=mdet
```

## Limitations / notes

- The KITTI00 sessions were subsampled 4x to stay under the 2 GB data budget, and the key-frame thresholds were scaled to match.
  The full-rate run (7.5 GB) was not done.
- Only KITTI00 is in the test data. The other KITTI sequences, HeLiPR merging, WildPlaces and Shenzhen are not provided.
- The demo writes into the mounted data dir (`pose_correct/`, `M-Detector/once_save|twice_save`). rviz visualisation
  (`load_cloud.launch`) was not used.
- CPU only; no GPU needed by the method.
- No upstream files were modified. Docker-only fixes are listed in the front matter.
