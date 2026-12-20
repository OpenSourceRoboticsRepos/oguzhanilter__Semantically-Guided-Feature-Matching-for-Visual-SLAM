# CLAUDE.md

## What this is

Example code for the ICRA 2024 paper *Semantically Guided Feature Matching for Visual SLAM*
(Ilter, Armeni, Pollefeys, Barath). Only the **map-initialisation** part of the authors'
ORB-SLAM2-based pipeline is published (README: the rest depends on VSO code that could not be
released). Each ORB (or SuperPoint/SIFT) keypoint gets a semantic descriptor: a binary
histogram of the semantic classes (19 Cityscapes-style IDs) that cover at least 10 % of the
keypoint's circular patch (`src/Frame.cc`). Frame-to-frame matching (`main.cc: matcher`)
mixes descriptor distance and the Hamming distance between semantic descriptors
(`dist = 0.9 * d_visual + 0.1 * d_max / n_classes * d_semantic`, Eq. 6 of the paper), then
ORB-SLAM2's `Initializer` (homography/fundamental RANSAC, `src/Initializer.cc`) recovers the
relative pose. `main.cc` compares semantic vs plain matching against ground truth: rotation
error and translation-direction error (degrees, RMS) and the number of successful
initialisations, over 250 reference frames x intervals 5/10/15 frames.

## Layout

- `main.cc` evaluation driver (matcher, error metrics, GT loader: KITTI 3x4 pose rows, despite the README's "TUM format")
- `src/`, `include/` ORB-SLAM2 Frame/Initializer, ORB/SuperPoint/SIFT extractors, SuperPoint net
- `weights/superpoint.pt` TorchScript SuperPoint, loaded from `./weights/` relative to the CWD
- `sample_input_directory/` 2 KITTI 00 frames (000000, 000010) + semantic label images, config, KITTI 00 GT (4541 poses)
- `dockerfile` (lowercase) upstream dev image: builds unpinned OpenCV master + contrib, LibTorch 1.9.1 CPU

## Known problems in the tracked code

- `main.cc` does not compile: `ORB = 0;` etc. at namespace scope, uninitialised `const float FEATURE_DIST_TRESHOLD`.
  Also the local `float FEATURE_DIST_TRESHOLD` in `main()` shadows the global used by `matcher`.
- SuperPoint/SIFT extractors are stack objects whose address outlives their scope (dangling pointer).
- `SPextractor.cc:34` `*model = torch::jit::load(...)` dereferences a null `shared_ptr` (segfault, exit 139).
- `DescriptorDistance` has no SIFT branch (returns nothing for SIFT).
- GT rows are indexed by image position, not frame number; the 2-image sample needs >= 235 images anyway.

## Build / run (Docker)

The replication files (`docker/Dockerfile.demo`, `.dockerignore`, `docker/`) leave the tracked files untouched:
`docker/patch_main.sh` writes fixed copies of `main.cc` (`main_fixed.cc`, and `main_pair.cc`
with 1 reference x interval 1 so it runs on the bundled pair; GT row taken from the file name)
and `src/SPextractor.cc` into the build tree; `docker/CMakeLists.txt` builds them against
Ubuntu 22.04's OpenCV 4.5.4 and LibTorch 1.9.1 CPU.

```bash
docker build -f docker/Dockerfile.demo -t osrr/sgfm:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/sgfm:demo                       # ORB pair demo
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_SUPERPOINT=1 osrr/sgfm:demo  # + SuperPoint
docker run --rm -v <data>:/data:ro osrr/sgfm:demo /opt/sgfm/bin/main_fixed /data             # full evaluation
```

`docker/run_demo.sh` prints `[demo] RESULT: PASS|FAIL`; criterion: both initialisations
succeed and the semantic one has rotation error < 1 deg and translation-direction error < 5 deg.
No GPU is needed (SuperPoint runs on CPU).
