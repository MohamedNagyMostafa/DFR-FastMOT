---
venue: ICRA
year: 2023
repo: MohamedNagyMostafa__DFR-FastMOT
url: https://github.com/MohamedNagyMostafa/DFR-FastMOT
commit: da99edd
paper: "DFR-FastMOT: Detection Failure Resistant Tracker for Fast Multi-Object Tracking Based on Sensor Fusion"
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/headless_main.cpp, docker/CMakeLists.txt, docker/run_demo.sh, docker/compare_tracks.py
base_image: ubuntu:20.04
gpu_required: "no"
data: bundled (pretrained 2D/3D detections for the 21 KITTI tracking training sequences, src/advanced_detection/det_2d and det_3d)
demo: Upstream KF unit test, then headless DFR-FastMOT tracking of all 21 KITTI training sequences from the bundled detections, compared row by row with the authors' shipped tracking outputs
run_command: docker build -t osrr/mohamednagymostafa__dfr-fastmot:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/mohamednagymostafa__dfr-fastmot:demo
result: partial
result_detail: "KF unit test passes; 21 KITTI training seqs (8006 frames, 28815 output rows) tracked, 20/20 seqs with a reference identical row-for-row to the authors' src/tracking outputs; association+memory+KF time 2.22 s on 3 CPUs (paper 1.48 s for 7,763 frames); MOTA not evaluated (KITTI labels need registration)"
fixes: headless driver replacing main.cpp's image/LiDAR streamers, YOLO and viewers (same per-frame pipeline and parameters); symlinks for the authors' hard-coded absolute detection/output paths in util.cpp; comparison uses the last run of src/tracking/0002.txt (file holds 8 appended runs)
image_size: 3.77 GB
build_minutes: 3
work_minutes: 35
date: "2026-12-18"
---

## Summary

DFR-FastMOT is a non-learning camera+LiDAR multi-object tracker (2D IoU + 3D Kalman-predicted
box association, 30-frame memory, constant-acceleration Kalman filter), plain C++11 with
OpenCV 4 / PCL 1.10 / Eigen3. The upstream CMake project (`Tracking_3D`, `TestTracker3D`)
builds unchanged on Ubuntu 20.04. Because `main.cpp` streams KITTI images and velodyne scans
(KITTI tracking needs registration, not downloaded) and opens blocking OpenCV/PCL viewers, a
headless driver runs the same per-frame pipeline on the pretrained detections the repo bundles.
For all 20 training sequences that have a reference, the output is identical row by row to the
tracking results the authors ship in `src/tracking/`. The paper's MOTA/HOTA numbers could not be
checked without KITTI labels, hence `partial`. Run CPU-only (`--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`,
builds with `-j3`).

## Repository

- `src/main.cpp`: full pipeline with hard-coded `BASE_DIR` (KITTI), YOLOv3 (commented out; pretrained
  detections used instead), projection (commented out), association, memory, KF, visualisation,
  `cv::waitKey(0)` after each frame (interactive).
- `src/util.cpp`: `Helper::addPretrainedDetection2D/3D` and `saveTrackingData` with the authors' absolute
  paths (`/home/mohamed/Desktop/Thesis Project/3D-MOT-FeatureBased/src/advanced_detection/...`,
  `/media/nagy/New Volume/Ubuntu/.../src/tracking/`), output opened in append mode.
- `src/advanced_detection/det_2d`, `det_3d`: detections for KITTI training 0000-0020 (no `det_3d/0017.txt`).
- `src/tracking/*.txt`: the authors' outputs for training sequences (0017 missing); `test_result_69/`: test set outputs.
- `test/KF_test.cpp`: Kalman filter unit test.
- No Dockerfile, no ROS, no neural network training (YOLOv3 weights not bundled, and unused by default).

## Steps

1. Read README, CMakeLists.txt, main.cpp, util.cpp and modules. The default main loop only uses
   images/point clouds for streaming (`hasNext`) and visualisation; the tracking itself consumes the
   bundled detections.
2. Wrote `docker/headless_main.cpp`: identical sequence of calls and parameters to `main.cpp`
   (`addPretrainedDetection2D/3D`, `runAssociation` with `IMAGE_2D_ASSOCIATIONIoU` + `LIDAR_3D_ASSOCIATION`
   thresholds {100, 10}, `updateAssociatedObjects`, `KF_Tracking(0.9, 0.9, 0.1, 1/1000)`, `saveTrackingData`,
   `reset`, `updateObjectStatus`), with the same timing window (association to KF). The frame count is
   the largest frame id in the detection files + 1 (matches the KITTI sequence lengths except 0017: 143
   vs 145, irrelevant since trailing frames without detections write nothing).
3. Dockerfile on `ubuntu:20.04` with `libopencv-dev` (4.2), `libpcl-dev` (1.10), `libeigen3-dev`;
   upstream `CMakeLists.txt` built as is (`-j3`), plus `docker/CMakeLists.txt` for the driver. The authors'
   absolute paths in `util.cpp` are mapped with symlinks (no upstream edit). Non-root `USER demo`.
   First build: 129 s apt + 48 s compile, 25 compiler warnings, no errors.
4. First run: 19/20 sequences matched; `0002` reference had 7619 rows vs our 973. The file contains 8
   appended runs (upstream appends to the output file; frame ids restart 7 times, one run truncated at
   808 rows); its last run (973 rows) is identical. `compare_tracks.py` now compares against the last run.
5. Second run: PASS.

## Result

```
[demo] 1/2 upstream unit test (test/KF_test.cpp)
Unit test: KF full stream estimations test passed.
Unit test: End
[demo] TestTracker3D exit code 0
[dfr] stream 0000 frames 154 detections 611 assoc+memory+KF time_ms 35.8324 (exit 0)
...
[dfr] stream 0020 frames 837 detections 5590 assoc+memory+KF time_ms 529.767 (exit 0)
[demo] total frames 8006, association+memory+KF time 2.225 s
[compare] 0000: ours 611 rows / 23 track ids, reference 611 rows, identical rows 611 -> MATCH
[compare] 0002: ours 973 rows / 24 track ids, reference 973 rows (last of several appended runs), identical rows 973 -> MATCH
...
[compare] 0017: 3 rows, no upstream reference file
[compare] 0020: ours 5590 rows / 154 track ids, reference 5590 rows, identical rows 5590 -> MATCH
[compare] 20/20 sequences identical to upstream outputs; 28815 rows written
[demo] RESULT: PASS (outputs identical to upstream src/tracking)
```

Whole container run: about 11 s.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/MohamedNagyMostafa__DFR-FastMOT.git
cd MohamedNagyMostafa__DFR-FastMOT
docker build -t osrr/mohamednagymostafa__dfr-fastmot:demo .
docker run --rm --cpus=3 osrr/mohamednagymostafa__dfr-fastmot:demo
# subset / keep outputs:
docker run --rm -e DFR_SEQS="0002 0006" -v <out>:/home/demo/tracking osrr/mohamednagymostafa__dfr-fastmot:demo
```

(On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used.)
The outputs are in KITTI tracking format and can be scored with the authors' evaluation repo
(https://github.com/MohamedNagyMostafa/KITTI-MOT.Bench-Evals) against KITTI `label_02` (KITTI account needed).

## Limitations / notes

- MOTA/HOTA (paper Tables I-III) not evaluated: KITTI tracking labels require registration. What is shown
  is that the released code, run on the released detections, reproduces the authors' released outputs
  bit-for-bit (to 1e-3) on all 20 training sequences with a reference.
- The occlusion/detection-failure simulations of the paper are not scripted in the repo; not run.
- Full `Tracking_3D` (image/LiDAR streaming, OpenCV/PCL viewers, `cv::waitKey(0)` per frame) compiles but
  was not run: needs KITTI images/velodyne/calib and a display. The per-frame YOLOv3 call is commented out
  upstream (`main.cpp:152`), but `main.cpp:103-108` still constructs the YOLO detector with `Device::GPU`, which
  loads `yolov3.cfg`/`yolov3.weights`/`coco.names` from the hard-coded `YOLO_BASE_PATH`
  (`src/object_detection_module/ObjectDetection.cpp:276-279`) and selects the CUDA backend (`:99-100`).
- Speed: 2.22 s for 8006 frames (association+memory+KF, 3 CPUs, with upstream's verbose stdout of the
  association matrices redirected to a file) vs the paper's 1.48 s for 7,763 frames; same order of magnitude,
  different hardware and frame count.
- `det_3d/0017.txt` is missing upstream, so sequence 0017 runs 2D-only (3 output rows); no reference for it.
- Code notes for upstream: `~Object()` deletes with inverted checks (`if(!ptr) delete ptr`), so nothing is
  freed (harmless leak); `addPretrainedDetection2D` stores the score with `stoi`; output file is opened in
  append mode, which is why `src/tracking/0002.txt` holds 8 concatenated runs.

## Reviewer note (2026-12-18)

Checked:
- run2.log reports `20/20 sequences identical to upstream outputs; 28815 rows written` and `[demo] RESULT: PASS`.
- `src/datatype/data_structure.cpp:234-237` has `if(!ptr) delete ptr` (inverted checks).
- `src/util.cpp:304` opens the output with `std::ios_base::app` at the authors' absolute path.
- `src/util.cpp:110` stores the 2D detection score with `std::stoi(data2D[5])` (`util.cpp:95` and `:106-109` are the frame id and box coordinates, which are integers).
- Only untracked files were added to the repo.

The result stays partial: the tracker reproduces the authors' own shipped outputs exactly, but MOTA/HOTA could not be evaluated (KITTI labels need registration). The occlusion and detection-failure experiments are not scripted in the repo, and a headless driver replaced main.cpp.
