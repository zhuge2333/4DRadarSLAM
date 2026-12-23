---
venue: ICRA
year: 2023
repo: zhuge2333__4DRadarSLAM
url: https://github.com/zhuge2333/4DRadarSLAM
commit: dd2ee8c
paper: "4DRadarSLAM: A 4D Imaging Radar SLAM System for Large-scale Environments based on Pose Graph Optimization"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/fetch_data.sh, docker/patches/link_and_init.patch, docker/demo/ (run_demo.sh, run_demo.py, evaluate.py, make_launch.py)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: authors' car park bag cp_2022-02-26.bag (3.7 GB) and gt_odom.txt, public Google Drive folder of the README"
demo: plays the car park bag through the three nodelets with APDGICP and GICP, with and without loop closure, and compares RE and ATE with the paper (rpg_trajectory_evaluation)
run_command: docker build -t osrr/zhuge2333__4dradarslam:demo . && docker run --rm -e RUNS=3 -v <data>:/data:ro osrr/zhuge2333__4dradarslam:demo
result: partial
result_detail: "cp sequence (246 m), 5421 of 5422 radar frames, 3 identical runs, t_rel % / r_rel deg/m / ATE m: APDGICP 5.37 / 0.0688 / 2.32 (paper 3.56 / 0.0369 / 2.61), with loop closure 4.96 / 0.0841 / 1.06 (paper 3.02 / 0.0448 / 2.35); with alignment on all poses the ATE is lower than the paper's and loop closure halves it (aligned on the first pose: 4.39 and 2.72 m), but the relative errors are 1.5 to 1.9 times larger and APDGICP does not beat GICP (5.21 / 0.0723 / 1.97), so the criterion fixed beforehand prints FAIL"
fixes: "packages.ros.org instead of snapshots.ros.org; upstream pull requests 19 (KeyFrame symbol missing in the odometry library) and 18 (uninitialised IMU indices), both by yi-wang-ai, applied as a patch in the image, although the APDGICP run gives the same trajectory without them; undeclared tf_conversions and GTSAM installed; headless launch without RViz; bag played at 1x instead of 3x because 3 CPUs lose 5 % of the frames at 3x"
image_size: 4.52 GB
build_minutes: 7
work_minutes: 180
date: "2026-12-23"
---

## Summary

The authors' system runs headless on their own car park recording, with their launch parameters, and tracks the whole 246 m loop. With the alignment of our criterion (all poses) the absolute error is lower than in the paper in all four configurations, and loop closure lowers it by more than half. This depends on the alignment, which we do not know for the paper: aligned on the first pose only, GICP is close to the paper and APDGICP is above it (see Result). The relative errors are higher than in the paper, and APDGICP, the paper's registration method, is not better than plain GICP here. The criterion written before the first run therefore fails (checks B, C and D), and the result is `partial`.

While looking for the reason we found that the APDGICP code (in the authors' other repository, `fast_apdgicp`) gives the elevation uncertainty to the range direction and the reverse. With that angle corrected (an experiment, not in the image), APDGICP gets better and, without loop closure, is slightly ahead of GICP in relative error.

## Repository

- Three nodelets: preprocessing (radar to lidar frame, ego velocity, filters), scan-to-keyframe odometry, and g2o pose graph with intensity scan context loops. The registration method APDGICP is in the authors' other repository, `fast_apdgicp`.
- Loop closure, barometer, GPS, dynamic-object removal and the ego-velocity guess are off in the released launch file.
- Data: the README's Google Drive folder holds one bag (`cp`, the car park) and its ground truth. Both download without an account. The other sequences are only in NTU4DRadLM, whose short link did not work in an earlier replication (403, cloud drive); it was not tried again. So one of the paper's five datasets is covered.
- The code has one trajectory export: the message `output_aftmapped` on `/command` writes the optimised keyframe poses to a fixed path under `/home/zhuge`.
- Issues and pull requests read, open and closed. No branch other than `main`. The seven forks checked change sensors, paths or parameters; we found no evaluation settings in their lists of changed files.

## Steps

**Pass criterion** (written 2026-12-23, before the first build and run; not changed afterwards)

Sequence `cp` (car park, 246 m). Reference: the cp values of the ICRA 2023 paper as quoted in arXiv 2411.17289 Table 2 (Methods 3 to 6) and, for GICP, in the authors' own arXiv 2309.00962 Table IV (t_rel % / r_rel deg/m / ATE m): APDGICP 3.56 / 0.0369 / 2.61; APDGICP with loop closure 3.02 / 0.0448 / 2.35; GICP 4.13 / 0.0552 / 3.96; GICP with loop closure 2.79 / 0.0511 / 2.54.
Measured with rpg_trajectory_evaluation (the tool the authors name): SE(3) alignment on all frames, sub-trajectories of 10 to 50 % of the length (tool default), RE = mean over all sub-trajectories, ATE = RMSE. Estimate = the file the back-end writes on the `output_aftmapped` command (optimised keyframe poses), the only trajectory export in the code. Median of at least three runs per configuration.

- A. No frame lost: in every run, number of odometry poses = number of radar frames played (tolerance 2 frames at the start or end).
- B. APDGICP without loop closure: t_rel <= 4.45 % (1.25 x), r_rel <= 0.0554 deg/m (1.5 x), ATE <= 3.92 m (1.5 x).
- C. APDGICP with loop closure: t_rel <= 3.78 %, r_rel <= 0.0672 deg/m, ATE <= 3.53 m (same factors).
- D. The paper's relative claims on cp: APDGICP has lower t_rel and lower ATE than FAST_GICP (both without loop closure), and loop closure lowers the ATE of APDGICP.

PASS = A and B and C and D. Reported but not part of it: Sim(3) alignment, dense odometry (`/odom`) with interpolated ground truth, FAST_GICP with loop closure, NDT_OMP.

1. **Paper.** The PDF is behind a paywall (ResearchGate answers 403), so we did not read the paper itself. Its cp numbers come from two arXiv papers, read as text and as page images: 2411.17289 (Table 2, which cites them from this paper) and 2309.00962 (Table IV, the authors' own dataset paper, GICP only). The two agree on GICP. A third, 2508.02187 (Table 5), gives the same APDGICP loop-closure values, "reported in the original paper".
2. **Build.** First attempt stopped with `tf_conversions/tf_eigen.h: No such file or directory`: the package is used but named neither in the README nor in `package.xml` (`ros-noetic-desktop-full` brings it, `ros-noetic-perception` and the README's `apt-get` line do not). GTSAM is not named either; `CMakeLists.txt` requires it (`find_package(GTSAM REQUIRED)`), but no source file includes it. We used `ros-noetic-gtsam` 4.2.0. The second build passed. The patch for pull requests 19 and 18 was applied from the start. The unpatched code was built and run later, see "The two pull requests" below: for the demo the patch is not needed.
3. **Checks before the runs**. The bag has 5428 radar frames, 5422 after the 0.5 s that upstream skips. The evaluator gives zero error for the ground truth against itself. Header and recording times of the radar agree to about 1 ms.
4. **First run**, at the authors' 3x rate: 5169 of 5422 frames, 5.68 / 0.0527 / 1.94. The lost frames are grouped in a few stretches; nothing is lost at 1x, so the loss comes from the 3 CPUs. The default rate of the demo was then set to 1x. The graph is optimised every 2 s of wall time, so it is updated more often per metre at 1x.
5. **Conventions** (first run). The ground truth is 245.85 m long (paper: 246 m) and starts at the identity, in the same axes as the estimate. Time offsets from -1 to 1 s do not reduce t_rel below 4.74 % (4.78 % without offset). A free rotation between the two bodies gives only 1 to 2 degrees, together with an absurd lever arm of 14 m. A wrong frame or offset does not explain the difference.
6. **Main runs**: 3 runs of 4 configurations at 1x, about 95 minutes. The three runs gave the same numbers: when no frame is lost, the result does not vary.
7. **Exploration after the FAIL** (one run each; not part of the criterion), see below.

## Result

```
[demo] median of 3 run(s): t_rel % / r_rel deg/m / ATE m (paper)
[demo]   FAST_APDGICP     5.37 / 0.0688 / 2.32   (3.56 / 0.0369 / 2.61)
[demo]   FAST_APDGICP+LC  4.96 / 0.0841 / 1.06   (3.02 / 0.0448 / 2.35)
[demo]   FAST_GICP        5.21 / 0.0723 / 1.97   (4.13 / 0.0552 / 3.96)
[demo]   FAST_GICP+LC     4.50 / 0.0738 / 0.70   (2.79 / 0.0511 / 2.54)
[demo] check A no frame lost: ok
[demo] check B APDGICP: FAIL
[demo] check C APDGICP + loop closure: FAIL
[demo] check D relative claims: FAIL
[demo] RESULT: FAIL
```

- **B, C**: ATE passes with alignment on all poses (0.89 and 0.45 times the paper's value); t_rel is 1.5 and 1.6 times, r_rel 1.9 times the paper's.
- **D**: loop closure lowers the ATE of APDGICP (2.32 to 1.06 m), as in the paper. APDGICP is not better than GICP in t_rel or ATE; only its r_rel is lower.
- One loop is closed, near the end of the route, in every run with loop closure.

The tool matches ground truth within 0.02 s and so uses only about 50 of the 117 to 119 keyframes. Our own evaluator interpolates the ground truth and uses all 5420 odometry poses; the picture is the same: APDGICP 4.95 / 0.0658 / 2.34, GICP 4.75 / 0.0667 / 2.18. Sim(3) alignment changes t_rel by at most 0.2 points.

**The ATE depends on the alignment** (checked on 2026-12-23 when preparing the pull request, with rpg_trajectory_evaluation; the relative errors do not change). ATE in m, run 1:

| | all poses (criterion) | first pose only | no alignment | paper |
| --- | --- | --- | --- | --- |
| APDGICP | 2.32 | 4.39 | 4.42 | 2.61 |
| APDGICP with loop closure | 1.06 | 2.72 | 2.73 | 2.35 |
| GICP | 1.97 | 4.06 | 4.10 | 3.96 |
| GICP with loop closure | 0.70 | 2.41 | 2.44 | 2.54 |

With the first pose only, both GICP rows are within about 5 % of the paper and both APDGICP rows are above it. So "lower than the paper" holds only for the alignment on all poses, and the paper may have used another one. Loop closure lowers the ATE in every case.

An independent group measured APDGICP on cp at 4.31 % and 0.0575 deg/m, and GICP at 4.09 % and 0.0576 deg/m (arXiv 2509.20674, Table I, a different averaging): also above this paper's values, and also with GICP ahead in t_rel. Do the remaining differences come from the sub-trajectory lengths or from launch settings that the paper used? With loop closure, our errors over the longest sub-trajectories (123 m) are 3.41 % (APDGICP) and 2.98 % (GICP), near the paper's 3.02 and 2.79. Not confirmed.

### Exploration after the FAIL

One run each, except where noted. "Keyframes" is the metric of the criterion; "all poses" is our evaluator on `/odom`.

| Variant | Rate, frames | Keyframes: t_rel / r_rel / ATE | All poses: t_rel / r_rel / ATE |
| --- | --- | --- | --- |
| APDGICP as released | 1x, 5421 | 5.37 / 0.0688 / 2.32 | 4.95 / 0.0658 / 2.34 |
| GICP | 1x, 5421 | 5.21 / 0.0723 / 1.97 | 4.75 / 0.0667 / 2.18 |
| APDGICP, elevation angle corrected (two runs, identical) | 1x, 5421 | 5.15 / 0.0623 / 1.99 | 4.33 / 0.0551 / 2.12 |
| same, with loop closure (one run at each rate, same values) | 1x and 2x, 5421 | 4.64 / 0.0783 / 0.69 | does not apply |
| APDGICP, `enable_frontend_ego_vel` | 2x, 5421 | 4.63 / 0.0669 / 1.83 | 4.45 / 0.0623 / 1.87 |
| APDGICP, `enable_dynamic_object_removal` | 2x, 5421 | 5.20 / 0.0735 / 1.87 | 4.68 / 0.0648 / 1.90 |
| NDT_OMP | 2x, 4970 (8 % lost) | 5.62 / 0.0696 / 2.13 | 5.54 / 0.0781 / 2.38 |

**The elevation angle in APDGICP.** `fast_apdgicp_impl.hpp:171` computes `elevation = atan2(sqrt(x*x + y*y), z)`, the angle from the vertical axis, and rotates `diag(s_x, s_y, s_z)` by it about y. For a point near the horizon the rotation is 90 degrees, so the range sigma `s_x` ends up vertical and the elevation sigma `s_z` along the ray. For a point at 50 m and 5 degrees elevation the code gives 0.87 m along the ray, where the range sigma is 0.11 m. The ego-velocity estimator of the same system uses the same formula with `- M_PI_2` (`radar_ego_velocity_estimator.cpp:81`), and with that term the axes come out right. We looked for a convention under which the code as it stands is right, and found none: the points arrive in the lidar frame (x forward, z up; median x 22 m), and for any direction in any frame the third axis of `yawAngle * pitchAngle`, which carries `s_z`, is exactly the ray (20000 random directions, difference below 1e-15). `cov_A` and `cov_B` are added afterwards and `trans` is the small motion between two frames, so they do not exchange the axes. The code has not changed since its only release (July 2023), the two issues of `fast_apdgicp` are about other things, and three later repositories that copy the file (Go-RIO, RIV-SLAM, 4DRadarSLAM_detailed) keep the line. The correction improves all three errors on this sequence, with and without loop closure. Without loop closure APDGICP is then slightly ahead of GICP in relative error (5.15 against 5.21 % on the keyframes, 4.33 against 4.75 % on all poses), and the ATE is about equal; with loop closure GICP keeps the lower t_rel (4.50 against 4.64 %). Repeated runs give the same numbers, so they show that the result is stable, not that it holds elsewhere: this is one sequence. None of the variants reaches the paper's relative errors, and we do not know which version of the code gave the paper's numbers.

Two smaller points, without effect here: `max_acceptable_angle` is 3 "degree" in the launch file but is compared with radians (`scan_matching_odometry_nodelet.cpp:494-496`), so the check does not act on rotations below 172 degrees; and `dist_var` is described in the README as the uncertainty at 100 m, while the code divides by 400 (this may be a convention that we do not know).

### The two pull requests

Checked on 2026-12-23. Both are by GitHub user yi-wang-ai; our patch has the same lines.

- **Unpatched code, the demo's launch:** it builds, starts and tracks 5421 of 5422 frames. The APDGICP trajectory is identical to the patched one, byte for byte. `ldd -r` does report the undefined symbol `radar_graph_slam::KeyFrame::KeyFrame(...)` in the odometry library, but it is only looked up when the first keyframe is made, and by then the back-end nodelet, which has it, is loaded in the same process.
- **#19 is needed in other cases.** Without the back-end nodelet the manager stops at the first keyframe (`symbol lookup error ... undefined symbol: radar_graph_slam::KeyFrame::KeyFrame`), and with `LD_BIND_NOW=1` the odometry nodelet does not load. With the patch, odometry without the back-end works.
- **#18:** four short starts (15 s of the recording) of the unpatched code with `enable_imu_fusion` (off by default) did not crash, so we did not reproduce the crash that its author reports. The indices are indeed not initialised in the source.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zhuge2333__4DRadarSLAM.git
cd zhuge2333__4DRadarSLAM
docker/fetch_data.sh <data>
docker build -t osrr/zhuge2333__4dradarslam:demo .
docker run --rm -v <data>:/data:ro osrr/zhuge2333__4dradarslam:demo
```

About 33 minutes for one run of each configuration; `-e RUNS=3` repeats them. `-e CONFIGS="FAST_APDGICP"` runs one method (the final line then says FAIL, because the comparison is incomplete). `-e LAUNCH_ARGS="enable_frontend_ego_vel:=true"` passes more launch arguments. Mount a writable folder and set `-e OUT=<folder>` to keep the trajectories. For the elevation experiment, add `- M_PI_2` to line 171 of `fast_apdgicp_impl.hpp` and build again.

## Limitations / notes

- One of the five datasets of the paper; the others were not available by plain download.
- The paper's numbers were taken from papers that quote it, not from the paper. Its alignment and sub-trajectory settings are unknown to us.
- Containers ran with `--cpus=3` and `OMP_NUM_THREADS=3`; builds with `make -j2`. The host was shared, so times are only indicative (median scan matching about 9 ms, graph optimisation 0.16 to 0.21 s).
- `LAUNCH_ARGS` was added to `run_demo.py` after the main runs; nothing else in the image changed.
- CPU only. The CUDA registration option was not built.

## Reviewer note (2026-12-23)

- **Errors computed again** from the raw trajectories with a separate script (all odometry poses, interpolated ground truth): APDGICP 4.85 % / 0.0644 deg/m / 2.34 m, GICP 4.64 / 0.0653 / 2.18, APDGICP with the corrected angle 4.24 / 0.0540 / 2.12. This agrees with the log to about 0.1 points in t_rel; the small difference comes from how the sub-trajectories are chosen.
- **Elevation angle, confirmed.** In `fast_apdgicp_impl.hpp`, for a point at (8, 3, 1), the first axis of `yawAngle * pitchAngle`, which carries the range sigma, is at 90 degrees to the line of sight, and the third axis, which carries the elevation sigma, lies along it. With `- M_PI_2`, as in `radar_ego_velocity_estimator.cpp`, the first axis is along the line of sight.
- **Why partial:** the system runs on the authors' recording without losing frames, and its absolute error, aligned on all poses, is lower than the paper's (aligned on the first pose only, this is not so for APDGICP), but the criterion failed: the relative errors are 1.5 to 1.9 times the paper's, and APDGICP is not ahead of GICP. The paper itself could not be read (paywall), so its evaluation settings are unknown to us. One of the five datasets was run.
