---
venue: IROS
year: 2023
repo: HKUST-Aerial-Robotics__Pagor
url: https://github.com/HKUST-Aerial-Robotics/Pagor
commit: 6da45bc
paper: Pyramid Semantic Graph-Based Global Point Cloud Registration with Low Overlap
languages: C++
ros: ROS 1 Noetic (catkin build and ros::package only, no nodes)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/summarize.py, docker/fetch_kitti_frames.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded authors' kitti_labels.zip (OneDrive, 107 MB: SalsaNext labels + calib + poses for KITTI 00/05/06/07/08) + KITTI odometry velodyne scans (00/05/07 full sequences reused from earlier replications; the 1782 hard-split scans of 06/08, ~3.4 GB, fetched from KITTI's S3 zip with HTTP range requests; the default demo needs 894 scans, ~1.7 GB)"
demo: upstream kitti_bm on the paper's KITTI hard split (10-15 m pairs) of sequences 00/05/06/07/08, every N-th pair, per-sequence success rate (RE<5 deg, TE<2 m) vs paper Table III; Segregator baseline via segregator.yaml
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__pagor:demo . && docker run --rm --cpus=3 --name osrr_pagor -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=42 -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
result: success
result_detail: "KITTI hard split, every 10th pair (4800 of 48026), authors' SalsaNext labels: Pagor success 90.5/90.1/96.5/86.4/82.4 % on 00/05/06/07/08 (paper Table III 90.38/89.36/97.42/88.43/81.66), upper bound 90.7/90.3/96.5/86.4/82.5 (paper 90.53/89.65/97.45/88.56/81.89); Segregator baseline (every 50th pair) 78.6/68.1/87.5/80.7/60.3 (paper 79.70/62.82/86.90/76.54/58.62); ~0.3-0.4 s per pair on 3 CPUs"
fixes: GTSAM >= 4.1 needed (GncOptimizer), built 4.1.1 from source with system Eigen and no -march=native; dataset path, split folder and sequence subset set through a generated config copy (config name and split_dir resolved relative to the package path); glog Log folder made writable for the non-root user; velodyne scans fetched per frame from KITTI's S3 zip instead of the 80 GB download; OneDrive download needs the redirect cookie (curl -c/-b)
image_size: 3.71 GB
build_minutes: 6
work_minutes: 100
date: "2026-12-13"
---

## Summary

Pagor registers two LiDAR scans without an initial guess using semantic labels: semantic objects (cars, trunks,
buildings, clustered with DCVC) become Gaussians. Correspondences are checked at several Wasserstein-distance
thresholds (the "pyramid" of consistency graphs). CLIPPER finds a maximum clique in each graph, each clique gives a
pose candidate (GNC-TLS in GTSAM), and geometric verification picks the best one. The Docker image (ROS Noetic,
PCL 1.10, GTSAM 4.1.1 from source) builds the upstream catkin package unchanged. It runs the authors' own KITTI
benchmark binary `kitti_bm` headless on the paper's hard split (pairs 10-15 m apart), with the SalsaNext labels the
authors released. No network is run or trained.

On every 10th pair (4800 pairs), the success rates match paper Table III within 0.1-2 points on all five sequences
(overall 88.9 %). The bundled Segregator baseline (TEASER++ solver) also lands within about 5 points of the paper's
Segregator row. All runs used `--cpus=3`, CPU only.

## Repository

- C++17 catkin package `pagor` (top-level `CMakeLists.txt` adds `pagor/`, the Pagor library with CLIPPER and the
  invariants, and `Thirdparty/segregator/`, Segregator/TEASER++ with the `Segregator` registrator class).
- Entry point: `examples/kitti_bm.cpp` + `src/kitti_benchmark.cpp`. It reads `configs/<name>`, loads poses and calib for
  00/05/06/07/08 and the pair lists in `data_split/kitti/`. It runs only the `hard` lists (`*_10to15.txt`, 48026
  pairs, the paper's Table III counts). `solver: clipper` (pagor.yaml) is Pagor; `solver: teaser` (segregator.yaml)
  is the Segregator baseline. An optional second argument keeps every N-th pair.
- ROS is used only for catkin and `ros::package::getPath`. There are no nodes or topics, so ROS_DOMAIN_ID does not matter
  (it is passed anyway).
- Data: KITTI odometry velodyne + the authors' SalsaNext label zip (README OneDrive link).

## Steps

1. Read the README, CMake files, loader and benchmark. The benchmark needs `<dataset_path>/SS/{velodyne,
   labels_salsanext, calib.txt, poses.txt}` for all five sequences. Paths come from the YAML, and the YAML and split
   folder are resolved relative to the package (`ros::package::getPath("pagor")`).
2. Labels: the README's OneDrive link at first answered `403 Access denied` to a plain `curl -I`. With a cookie jar
   (`curl -L -c cj -b cj '...&download=1'`) it serves `kitti_labels.zip`, 107 MB. The zip unpacks to 6.3 GB:
   `labels_salsanext` for every scan of 00 (4541), 05 (2761), 06 (1101), 07 (1101) and 08 (4071), plus `calib.txt`
   and `poses.txt` per sequence. These are released SalsaNext predictions: no inference or training was needed.
3. Scans: KITTI velodyne for 00 and 05 (STD replication) and 07 (SSC replication) were already on this machine.
   They were hard-linked into the label tree. `docker/fetch_kitti_frames.py` reads the split files and fetches only
   the needed scans of 06 and 08 (1782 scans, ~21 min at ~85 scans/min) from KITTI's S3 zip with HTTP range requests
   (`remotezip`). A check over all 1782 fetched scans found that each scan's point count equals its label count.
4. Dockerfile: `ros:noetic-ros-base-focal` with apt PCL/glog/yaml-cpp/TBB/pcl_ros. `pagor/include/estimator/solve_icp.h`
   uses `gtsam::GncOptimizer`, which is not in GTSAM 4.0, so GTSAM 4.1.1 is built from source (system Eigen, no
   `-march=native`, TBB off; ~3.5 min with -j3). The catkin_make of the upstream tree then built at the first attempt
   (the two `package.xml` files named `pagor` are fine: catkin stops at the top-level one). Total build ~6 min, image
   3.71 GB.
5. `docker/run_demo.sh` writes a temporary copy of `configs/$CONFIG` with `dataset_path` set to the mount. It also
   writes a temporary split folder holding only the `$SEQS` files, because missing split files are skipped silently.
   Both paths are passed relative to the package path, since the binary prepends it. The script then runs `kitti_bm`
   with `$DOWNSAMPLE`, keeps the log in `$OUT_DIR` (default a `mktemp -d`), and `docker/summarize.py` parses the
   per-pair lines. The image runs as the non-root user `pagor`, and glog's `<package>/Log` folder is made writable
   for it.
6. Smoke test on seq 07 (DOWNSAMPLE=100, 28 pairs): Pagor 22/28 and Segregator 23/28.
7. Evaluation (both containers `--cpus=3`, run in parallel): Pagor at DOWNSAMPLE=10 (4800 pairs, ~45 min) and
   Segregator at DOWNSAMPLE=50 (959 pairs, ~15 min).
8. Default command (DOWNSAMPLE=100, all five sequences, 478 pairs, a few minutes): PASS.

## Result

Pagor, hard split, every 10th pair (`-e DOWNSAMPLE=10`):

```
[demo] seq  pairs  success  upper_bound  mean_reg_ms
[demo] 00  2126/2126  0.905  0.907  224
[demo] 05  1160/1160  0.901  0.903  94
[demo] 06   282/282   0.965  0.965  178
[demo] 07   287/287   0.864  0.864  230
[demo] 08   945/945   0.824  0.825  127
[demo] overall: 4268/4800 pairs registered within RE<5deg, TE<2m (0.889)
[demo] RESULT: PASS
Seq: 0 hard Succ ratio: 0.904986 upper bound: 0.907338 Time: 390.862ms Feature time: 71.743ms Reg time: 224.249ms Vote time: 94.8699ms
```

Segregator baseline (`-e CONFIG=segregator.yaml -e DOWNSAMPLE=50`):

```
[demo] 00   425/425   0.786
[demo] 05   232/232   0.681
[demo] 06    56/56    0.875
[demo] 07    57/57    0.807
[demo] 08   189/189   0.603
[demo] overall: 701/959 pairs registered within RE<5deg, TE<2m (0.731)
```

| Success rate % (hard, 10-15 m) | 00 | 05 | 06 | 07 | 08 |
|---|---|---|---|---|---|
| Pagor, paper Table III | 90.38 | 89.36 | 97.42 | 88.43 | 81.66 |
| Pagor, this run (1/10 of pairs) | 90.5 | 90.1 | 96.5 | 86.4 | 82.4 |
| Pagor upper bound, paper | 90.53 | 89.65 | 97.45 | 88.56 | 81.89 |
| Pagor upper bound, this run | 90.7 | 90.3 | 96.5 | 86.4 | 82.5 |
| Segregator, paper | 79.70 | 62.82 | 86.90 | 76.54 | 58.62 |
| Segregator, this run (1/50 of pairs) | 78.6 | 68.1 | 87.5 | 80.7 | 60.3 |

Default demo (`DOWNSAMPLE=100`, 478 pairs): 91.5/92.2/92.9/71.4/86.2 %, overall 0.895, `[demo] RESULT: PASS`.

## How to reproduce

Run these commands from the root of your Pagor checkout containing this Dockerfile.
To validate the contribution before merge, check out the PR branch first.

```
docker build --progress=plain -t osrr/hkust-aerial-robotics__pagor:demo .
# authors' SalsaNext labels + calib + poses (107 MB); the cookie jar is needed for the OneDrive redirect
curl -L -c cj.txt -b cj.txt -o kitti_labels.zip \
  'https://hkustconnect-my.sharepoint.com/:u:/g/personal/zqiaoac_connect_ust_hk/Ebw6JHkgeKBMhOARra0zNz4BxqK44ye5Qli0el-_g7ioiw?e=nrT4Ji&download=1'
unzip kitti_labels.zip -d <dl>          # <data> = <dl>/kitti_labels/dataset/sequences
pip install remotezip
python3 docker/fetch_kitti_frames.py <data> --downsample 100     # 894 scans, ~1.7 GB, ~11 min
docker run --rm --cpus=3 --name osrr_pagor -e ROS_DOMAIN_ID=42 -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
# finer evaluation / baseline:
python3 docker/fetch_kitti_frames.py <data> --downsample 10
docker run --rm --cpus=3 -e DOWNSAMPLE=10 -e OUT_DIR=/out -v <out>:/out -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
docker run --rm --cpus=3 -e CONFIG=segregator.yaml -e DOWNSAMPLE=50 -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
```

Options: `SEQS` (default `00 05 06 07 08`), `DOWNSAMPLE` (default 100; 1 = all 48026 pairs, several hours on
3 CPUs), `CONFIG` (`pagor.yaml` | `segregator.yaml`), `MIN_SUCC` (PASS threshold on overall success, default 0.5),
`OUT_DIR`. On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void` (CPU only).

## Limitations / notes

- Evaluated on 1/10 of the pairs (Pagor) and 1/50 (Segregator), not on all 48026 pairs (~4.5 h on 3 CPUs). Still,
  the per-sequence rates are within about 1 point of Table III, except 06 (-0.9) and 07 (-2.0, only 287 pairs).
- Results are not fully deterministic: the same 28 seq-07 pairs gave 22/28 in one run and 20/28 in another.
- Only the hard split is run: `kitti_benchmark.cpp` skips easy/medium on purpose (the paper does not report them).
- Paper timings (Table V, solver components) were not reproduced as such. End-to-end time per pair here is
  ~0.3-0.4 s (load + clustering + registration + verification, 3 CPUs, shared host).
- The paper's other experiments (TEASER++/Quatro/V-GICP baselines, indoor dataset, ablations) are not part of the
  repository's runnable code and were not reproduced. The labels are the authors' SalsaNext predictions; SalsaNext
  itself was not run.
- The 06/08 scans were fetched selectively; 00/05/07 were full sequences reused from earlier replications.
