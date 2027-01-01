---
venue: TRO
year: 2017
repo: raulmur__ORB_SLAM2
url: https://github.com/raulmur/ORB_SLAM2
commit: f2e6f51
paper: "ORB-SLAM2: An Open-Source SLAM System for Monocular, Stereo, and RGB-D Cameras"
languages: C++
ros: none (optional ROS 1 examples, not built)
upstream_docker: none
replication_files: docker/Dockerfile, docker/Dockerfile.dockerignore, docker/build_headless.sh, docker/orbslam2_demo.py, docker/trajectory_error.py, docker/synthetic_room.py
base_image: ubuntu:16.04
gpu_required: "no"
data: "local copies: EuRoC MAV stereo, 10 of 11 sequences (all those with a value in the paper), TUM RGB-D, 4 of 7 sequences; KITTI not run (no right images at hand); vocabulary bundled"
demo: "stereo_euroc and rgbd_tum at the camera rate, 5 runs per sequence, compared with Tables II and III; without data: a synthetic stereo room"
run_command: "docker build -t orb_slam2 -f docker/Dockerfile . && docker run --rm --cpus=4 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro -v <out>:/out orb_slam2 python3 docker/orbslam2_demo.py --runs 5"
result: success
result_detail: "median RMSE of 5 runs within the limits set beforehand in all 14 sequences: EuRoC stereo mean 0.041 m (paper 0.044 m), e.g. V1_01 0.035 (0.035), V1_02 0.020 (0.020), V1_03 0.049 (0.048), MH_04 0.105 (0.119); TUM RGB-D fr1/desk 0.015 (0.016), fr1/desk2 0.022 (0.022), fr2/desk 0.009 (0.009), fr3/office 0.012 (0.010); 2 of 70 runs lost tracking for a while; Table I (KITTI) and 3 TUM sequences not run"
fixes: "no change to the authors' code; viewer switched off in copies of the examples; Ubuntu 16.04 and Pangolin v0.5; make -j3 instead of make -j; EuRoC ground truth moved from the IMU body to the left camera; three EuRoC bags with rounded stamps renamed to the stamps of the ASL release"
image_size: 1.0 GB
build_minutes: 3
work_minutes: 200
date: "2027-01-01"
---

## Summary

The authors' code compiles without changes on Ubuntu 16.04 and gives the accuracy of the paper. Every sequence was run 5
times at the camera rate, as in the paper, and the medians were compared with Table II (EuRoC, stereo) and Table III (TUM
RGB-D). All 14 sequences are within the limits written down before the first run. Most medians differ from the paper by
less than 0.005 m; the largest difference is MH_04 (0.105 m, paper 0.119 m).

Not covered: Table I (KITTI), three sequences of Table III (fr1/room, fr2/xyz, fr3/nst), V2_03 (marked as lost in the
paper), Table IV as a breakdown by thread, and the monocular mode.

One point for anybody who compares: the EuRoC ground truth is the pose of the IMU body, and ORB-SLAM2 gives the left
camera, 7 cm away. Without moving one to the other the error of V1_01 is 0.087 m instead of 0.035 m. Upstream issue 270
reports errors of this size (V1_02: 0.065 m; ours without the correction: 0.063 m).

## Repository

C++11 library with examples for monocular, stereo and RGB-D input. DBoW2, g2o and the vocabulary are included. Needs
Pangolin, OpenCV and Eigen. GPLv3. The examples read images from a folder, call the tracker, and sleep until the next
time stamp. No frame is skipped when the computer is late.

## Steps

1. Read the paper (arXiv 1610.06475; text and page images). Protocol: 5 runs, median, "absolute translation RMSE
   proposed in [3]", which is the TUM benchmark: rigid alignment, no scale.
2. Wrote the criterion before the first build. It was not changed:
   - C1: every run ends normally, and at least 90 % of the frames have a pose (median of 5 runs);
   - C2: EuRoC medians at most paper + max(0.010 m, 25 %), in each of the 10 sequences;
   - C3: TUM medians at most paper + max(0.005 m, 25 %), in each of the 4 sequences;
   - C4: mean of the EuRoC medians within 25 % of the paper's mean (0.0435 m).
   - Judged with the ground truth at the left camera; the uncorrected ground truth and the alignment with scale are only
     printed.
3. Data: EuRoC MH_04, MH_05, V1_01, V1_02 in the ASL format and the other six as bags, all from earlier work; the bags were
   converted without loss. In the bags of V1_03, V2_01 and V2_02 the stamps are rounded to 0.1 microseconds, so
   the file names did not match the authors' lists (`EuRoC_TimeStamps/*.txt`); with the official stamps every image of the
   lists is there, left and right. TUM: every file of the authors' association lists is there.
4. The other three TUM sequences were not at hand, and the `robots.txt` of the TUM server excludes automatic clients like
   ours, so nothing was downloaded there. KITTI needs the left and right images; only the left colour images of 09 and 10
   were at hand.
5. Build: Ubuntu 16.04 (GCC 5.4, OpenCV 2.4.9.1, Eigen 3.3 beta) is named in the README. Pangolin v0.5. Library and all
   examples compiled at the first attempt, without the changes to `usleep`, Eigen or OpenCV that newer systems need. The
   steps of `build.sh` are called one by one, because it uses `make -j` without a limit.
6. Viewer: `docker/build_headless.sh` makes copies of three examples in which the last argument of `System` is false, and
   which also print the number of late frames and the time of the loop. Its first version missed `-lGL` (link error).
7. Evaluator: `docker/trajectory_error.py`. Compared with the first author's script (`raulmur/evaluate_ate_scale`,
   4e1fa9b, Python 2) on one run of each of the 14 sequences, with scale and with the scale set to 1: equal to all six
   decimals printed.
8. Runs: 14 sequences x 5, one at a time, 2 h 40 min.
9. Control with the authors' unchanged programs, viewer on, on a virtual display (`--viewer`): V1_02 0.0194 m, fr1/desk
   0.0153 m, the same as without viewer.

## Result

Medians of 5 runs, RMSE in metres. "Body" is the same run against the uncorrected ground truth, "scale" the alignment with
scale (neither is judged).

| Sequence | Paper | Ours | 5 runs | Limit | Body | Scale |
| --- | --- | --- | --- | --- | --- | --- |
| V1_01 | 0.035 | 0.0351 | 0.0358 0.0348 0.0351 0.0347 0.0353 | 0.0450 | 0.0872 | 0.0323 |
| V1_02 | 0.020 | 0.0201 | 0.0201 0.0229 0.0199 0.0210 0.0174 | 0.0300 | 0.0634 | 0.0154 |
| V1_03 | 0.048 | 0.0486 | 0.0486 0.0757 0.0378 0.0663 0.0482 | 0.0600 | 0.0794 | 0.0443 |
| V2_01 | 0.037 | 0.0416 | 0.0403 0.0416 0.0534 0.0444 0.0400 | 0.0470 | 0.0650 | 0.0355 |
| V2_02 | 0.035 | 0.0287 | 0.0318 0.0285 0.0309 0.0287 0.0216 | 0.0450 | 0.0578 | 0.0263 |
| MH_01 | 0.035 | 0.0334 | 0.0283 0.0301 0.0368 0.0334 0.0351 | 0.0450 | 0.0380 | 0.0173 |
| MH_02 | 0.018 | 0.0212 | 0.0181 0.0257 0.0212 0.0180 0.0217 | 0.0280 | 0.0507 | 0.0168 |
| MH_03 | 0.028 | 0.0257 | 0.0276 0.0305 0.0257 0.0242 0.0247 | 0.0380 | 0.0378 | 0.0250 |
| MH_04 | 0.119 | 0.1049 | 0.0879 0.1156 0.1181 0.0765 0.1049 | 0.1487 | 0.0949 | 0.0866 |
| MH_05 | 0.060 | 0.0526 | 0.1035 0.0466 0.0526 0.0528 0.0474 | 0.0750 | 0.0544 | 0.0448 |
| EuRoC mean | 0.0435 | 0.0412 | | | | |
| fr1/desk | 0.016 | 0.0154 | 0.0147 0.0158 0.0152 0.0166 0.0154 | 0.0210 | | 0.0151 |
| fr1/desk2 | 0.022 | 0.0223 | 0.0214 0.0227 0.0183 0.0247 0.0223 | 0.0275 | | 0.0222 |
| fr2/desk | 0.009 | 0.0088 | 0.0088 0.0080 0.0109 0.0076 0.0091 | 0.0140 | | 0.0077 |
| fr3/office | 0.010 | 0.0116 | 0.0116 0.0098 0.0095 0.0120 0.0122 | 0.0150 | | 0.0114 |

Single runs vary: V1_03 run 2 (0.076 m) and run 4 (0.066 m) and MH_05 run 1 (0.104 m) are above the limit for the median.
In MH_05 run 1 no loop was detected; in the other four runs one was.

**Lost frames.** Two of the 70 runs lost tracking and found the map again later: fr1/desk run 5 (138 of 573 frames without
a pose) and fr1/desk2 run 3 (364 of 620). Their errors cover fewer frames; without these two runs the medians are 0.0155
and 0.0225 m. In four runs of V1_02 and four of V2_01 about 100 frames (5 to 6 %) have no pose; in V1_02 these are two restarts of the
map just after the start.

**Timing.** Intel i7-11700KF, 4 CPUs of a shared host (paper: i7-4790, 8 threads). The quota never held the program back.

| Sequence | Tracking, median / mean (ms) | Late frames (%), 5 runs | Loop (s), 5 runs | Nominal (s) | Achieved rate (Hz) | Host load, 5 runs |
| --- | --- | --- | --- | --- | --- | --- |
| V1_01 | 25.7 / 26.7 | 0.0 3.7 1.7 0.3 0.4 | 167 163 163 160 160 | 146 | 17.9 | 3.3 2.4 2.4 7.3 7.4 |
| V1_02 | 25.3 / 26.1 | 0.4 0.6 2.1 0.3 0.4 | 98 98 94 94 94 | 85 | 18.2 | 4.0 1.8 1.5 6.0 6.7 |
| V1_03 | 25.3 / 26.0 | 0.7 0.9 1.0 0.9 0.5 | 121 150 126 124 122 | 107 | 17.4 | 3.4 1.4 2.8 6.6 6.5 |
| V2_01 | 23.3 / 23.8 | 0.3 0.1 0.1 0.0 0.0 | 131 148 136 132 132 | 114 | 17.3 | 3.0 3.2 5.7 5.0 5.2 |
| V2_02 | 27.4 / 28.6 | 0.9 1.5 1.7 2.1 1.7 | 135 150 139 136 136 | 117 | 17.3 | 3.9 4.8 6.1 4.6 5.7 |
| MH_01 | 31.6 / 35.0 | 7.8 6.2 15.0 12.8 9.3 | 239 231 235 223 222 | 184 | 15.9 | 4.0 6.6 6.0 6.1 6.2 |
| MH_02 | 28.6 / 32.0 | 4.6 4.7 8.6 10.1 6.5 | 180 189 189 182 181 | 152 | 16.7 | 4.9 5.2 6.3 7.2 8.7 |
| MH_03 | 32.4 / 33.5 | 7.4 4.6 15.6 4.6 5.7 | 161 168 165 160 160 | 135 | 16.8 | 4.0 4.3 8.1 6.6 6.5 |
| MH_04 | 26.9 / 28.9 | 6.6 2.6 1.3 1.1 3.5 | 118 112 116 111 112 | 102 | 18.2 | 3.1 5.0 7.8 5.8 3.8 |
| MH_05 | 27.2 / 28.7 | 3.3 2.8 5.4 1.9 2.5 | 131 125 131 125 125 | 114 | 18.1 | 2.6 4.7 8.1 7.0 4.4 |
| fr1/desk | 17.8 / 18.2 | 1.7 1.2 0.7 1.2 1.0 | 31 33 24 24 24 | 20 | 23.5 | 4.3 4.6 8.2 7.0 4.3 |
| fr1/desk2 | 18.1 / 18.3 | 4.8 2.6 0.0 0.6 4.2 | 35 26 26 26 26 | 21 | 23.7 | 2.9 4.6 7.7 6.8 4.2 |
| fr2/desk | 17.0 / 19.1 | 8.6 2.6 3.0 1.0 10.7 | 225 122 123 122 126 | 99 | 23.5 | 2.9 4.2 7.3 6.4 3.0 |
| fr3/office | 18.7 / 19.8 | 6.3 3.2 2.2 2.6 14.6 | 218 107 107 107 112 | 87 | 23.1 | 2.0 3.7 6.9 7.1 3.0 |

"Late" means that tracking took longer than the camera period (0 to 16 % of the frames). Late frames are still processed.
The loop is slower than the camera (16 to 18 Hz instead of 20, 23 Hz instead of 30), because the examples subtract only
the tracking time from the waiting time, not the reading and rectification of the images. The mapping threads therefore
have a little more time than with a live camera; this is how the authors' examples work. In run 1 of fr2/desk and fr3/office
the loop took twice as long as later (225 and 218 s), probably because the images were not yet in the disk cache; the errors
of these runs are like those of the others. Mean tracking time in Table IV: 41.7 ms (V2_02, with rectification) and
25.6 ms (fr3/office).

```
mean of the EuRoC medians 0.0412 m, paper 0.0435 m, ratio 0.95
[demo] RESULT: PASS (14 sequences, 5 runs each)
```

Without data:

```
synthetic stereo room: 160 of 160 frames, RMSE 0.0112 m, path 4.7 m, median tracking 22.8 ms
[demo] RESULT: PASS (synthetic check only; mount the data for the paper's tables)
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/raulmur__ORB_SLAM2.git
cd raulmur__ORB_SLAM2
docker build -t orb_slam2 .
# check without data (1 minute)
docker run --rm --cpus=4 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void orb_slam2
# the paper's tables, with any of the sequences; 2 h 40 min for 14 sequences x 5 runs
docker run --rm --cpus=4 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void --user "$(id -u):$(id -g)" \
  -v <data>:/data:ro -v <out>:/out orb_slam2 python3 docker/orbslam2_demo.py --runs 5
```

`<data>/euroc/<sequence>/mav0/{cam0,cam1,state_groundtruth_estimate0}` is the ASL format of EuRoC (`MH_01_easy`, ...);
`<data>/tum/rgbd_dataset_freiburg1_desk/{rgb,depth,groundtruth.txt}` the TUM format. `--only MH_01 fr1/desk` selects
sequences, `--viewer` runs the authors' programs unchanged on a virtual display. For a sequence that is at hand as a bag:
`docker/bag_to_asl_stereo.py` (Python 3.8 or later, outside the image; only in the fork, not in this pull request).

These are the commands of the tested setup in the fork. With the files of this pull request only the build command is
different: `docker build -t orb_slam2 -f docker/Dockerfile .`

## Limitations / notes

- KITTI (Table I) was not run, so the stereo results on long outdoor routes are not checked. fr1/room, fr2/xyz and fr3/nst
  are not checked either; the demo includes them if they are present.
- The paper does not say in which frame the EuRoC ground truth was used. That it was the camera frame is our conclusion from
  the numbers: with it all ten sequences agree, without it V1_01, V1_02 and others are far off. The same step is described
  in the README of ORB-SLAM3 (see "Test of this branch").
- V1_02 and V1_01 have a scale of 1.008 against the ground truth, so the alignment with scale gives smaller errors. The paper
  speaks of the TUM metric, which has no scale.
- The 4 % depth scale of the freiburg2 sequences that the paper mentions is already in `TUM2.yaml` (5208 instead of 5000).
- The results differ between runs because of the threads. One run per sequence can miss the limits, which are for medians.
- The code is built with `-march=native`: an image built on one type of CPU may not start on an older one.
- `docker run` used `--cpus=4`; builds used 3 jobs. Other programs ran on the same computer; the load is in the table.
- The image was rebuilt after the runs with a changed documentation file only; the demo without data and the control with the viewer were run with the final image.

## Reviewer note (2027-01-01)

The errors of all 70 runs were computed again from the saved trajectories with separate code (ground truth interpolated at the image stamps instead of nearest stamps, cam0 offset read from
the dataset's sensor.yaml): every median agrees within 0.0002 m, all 14 are within the limits, EuRoC mean 0.0412 m. The criterion file dates from before the first build. Result kept as success:
Table II (EuRoC) is complete for all sequences with a value in the paper; KITTI and three TUM sequences are open. No ready-made image is published, because the code is compiled with
`-march=native` and may not start on another type of processor.

## Test of this branch

On 2027-01-01 the image was built from a fresh clone of this branch (the layers with the Ubuntu packages and Pangolin came
from the earlier build). Compared with the fork, the Dockerfile is in `docker/`, `docker/Dockerfile.dockerignore` replaces
`.dockerignore`, and `docker/bag_to_asl_stereo.py` is left out; the other scripts are the same. 4 CPUs, 16 GB, other programs
on the same computer.

Without data: 160 of 160 frames, RMSE 0.0112 m, PASS.

| Sequence | Runs | Median RMSE (m) | Smallest, largest (m) | Limit (m) | Frames with a pose, median | Runs that lost tracking for a while |
| --- | --- | --- | --- | --- | --- | --- |
| V1_02 | 3 | 0.0213 | 0.0211, 0.0225 | 0.0300 | 94.3 % | see "Lost frames" |
| fr1/desk, first test | 3 | 0.0161 | 0.0153, 0.0194 | 0.0210 | **76.4 %** | 2 |
| fr1/desk, second test | 10 | 0.0154 | 0.0146, 0.0428 | 0.0210 | 100 % | 4 |
| fr1/desk2, second test | 10 | 0.0214 | 0.0178, 0.0239 | 0.0275 | 99.9 % | 3 |

**The first test (V1_02 and fr1/desk, 3 runs each) ended with FAIL**: the errors are within the limits, but two of the three
runs of fr1/desk lost tracking, so the median share of frames with a pose was below the 90 % of criterion C1. The second test
was made to see how often this happens; it ended with PASS. The criterion was not changed.

The loss of tracking is therefore more frequent than "2 of 70 runs" suggests, because it only concerns these two sequences:
with the 5 runs above, 7 of 18 runs of fr1/desk and 4 of 15 runs of fr1/desk2. It is always the same part of the sequence:
about frames 160 to 305 of 573 in fr1/desk, and 49 to 412 of 620 in fr1/desk2. After it the camera is found again in the same
map. The error of such a run covers only the other frames. The cause was not studied. The largest error, 0.0428 m in fr1/desk,
is from a run without loss of tracking, in which 114 of 573 frames were late.

**Ground truth of EuRoC.** ORB-SLAM3, a later system of the same group, explains in its README that the ground truth is given
for the IMU body and the trajectories for the left camera, and has the converted ground truth in
`evaluation/Ground_truth/EuRoC_left_cam`. For V1_01, V1_02 and MH_04 these files are equal to the ground truth moved by
`docker/trajectory_error.py` (largest difference 0.00002 m), and give the same medians for the runs above: 0.035, 0.020 and
0.105 m.
