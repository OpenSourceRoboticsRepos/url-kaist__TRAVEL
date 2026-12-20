# CLAUDE.md

Guidance for Claude Code (claude.ai/code) when working in this repository.

## What this is

TRAVEL (Oh et al., RA-L 2022, "Traversable Ground and Above-Ground Object Segmentation Using Graph
Representation of 3D LiDAR Scans"). Two-step, learning-free segmentation of a single LiDAR scan:

1. **TGS** (traversable ground segmentation, `cpp/travel/core/travel/tgs.hpp`): the scan is binned into a
   tri-grid field (TGF) of triangular nodes; each node gets a plane by PCA on lowest-point seeds; the
   dominant ground node is found and a breadth-first traversal over node edges accepts neighbours whose
   local convexity/concavity is acceptable; refinement re-labels points per node.
2. **AOS** (above-ground object segmentation, `cpp/travel/core/travel/aos.hpp`): the non-ground points are
   projected to a range image; horizontal and vertical (inter-ring, binary-search) linkages with skip /
   extension windows merge points into clusters.

## Layout

- `cpp/travel/` header-only core (Eigen only; PCL and Boost were dropped in v1.1). `types.hpp` replaces the
  PCL point cloud. `kitti_loader.hpp` reads `<seq>/velodyne/%06d.bin`, counting consecutive frames from 0.
- `cpp/examples/src/run_travel_kitti.cpp` standalone CLI on one KITTI-layout frame.
- `cpp/tests/regression_kitti.cpp` bit-identical regression against `cpp/tests/data/kitti00_000000_gold.bin`
  (input: the `test-data-v1` release asset `kitti00_000000.bin`, not in the repo).
- `python/` pybind11 bindings `travel_seg` (scikit-build-core); `python/tests/test_smoke.py` synthetic tests.
- `ros/` ROS 2 (Humble/Jazzy) node wrapper; ROS 1 lives at tag `v0.1`.
- `dockerfiles/` upstream ROS Noetic Dockerfile from the ROS 1 era (clones a `docker` branch that no longer
  exists and launches `run.launch`, which is gone); not used by the replication.

## Build

```
cmake -S cpp/travel -B build -DTRAVEL_BUILD_EXAMPLES=ON -DTRAVEL_BUILD_TESTS=ON
cmake --build build -j3
pip install ./python        # fetches pybind11 at master unless FETCHCONTENT_SOURCE_DIR_PYBIND11 is set
```

Default parameters (KITTI-tuned) are in `ros/config/kitti_params.yaml`, mirrored by
`python/travel_seg/_config.py` and hard-coded in the example and regression harness.

## Docker (replication)

- `Dockerfile` (ubuntu:22.04): builds the core, example, regression harness and the Python bindings with
  pybind11 pinned to v2.13.6; non-root user `travel`; `CMD docker/run_demo.sh`.
- `docker/run_demo.sh`: pytest smoke tests, `run_travel_kitti` on one scan, the KITTI regression if the
  fixture is mounted at `/fixtures/kitti00_000000.bin`, then `docker/eval_rellis.py`.
- `docker/fetch_rellis.py`: downloads a labelled RELLIS-3D subset (Ouster OS1-64 scans + point labels) from
  Hugging Face with HTTP range requests (no registration) into SemanticKITTI layout.
- `docker/eval_rellis.py`: per-scan ground precision / recall / F1 / accuracy (mean, std as in the paper's
  Table III) against RELLIS-3D labels, a single-plane RANSAC baseline, AOS cluster counts and timing;
  prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/url-kaist__travel:demo .
python3 docker/fetch_rellis.py <data>/rellis_ds50 --stride 50      # optional, ~273 scans
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>/rellis_ds50:/data:ro osrr/url-kaist__travel:demo
```

Without `/data`, the demo downloads every 500th scan (30 scans) itself.
