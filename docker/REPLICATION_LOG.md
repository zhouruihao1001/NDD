---
venue: IROS
year: 2022
repo: zhouruihao1001__NDD
url: https://github.com/zhouruihao1001/NDD
commit: 4a22cc0
paper: "NDD: A 3D Point Cloud Descriptor Based on Normal Distribution for Loop Closure Detection"
languages: MATLAB (C++ headers only, no implementation)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.m, docker/octave_shims/{pointCloud,pcdownsample,pca,mean2}.m
base_image: ubuntu:22.04
gpu_required: "no"
data: bundled (KITTI 08 scans 1684, 209) + downloaded 6 KITTI 00 scans from Patchwork++ repo (12 MB) as non-loop controls
demo: Octave runs upstream NDD_demo.m on the KITTI 08 reverse-loop pair, then compares with 6 non-loop KITTI 00 scans and yaw-rotated copies
run_command: docker build -t osrr/zhouruihao1001__ndd:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/zhouruihao1001__ndd:demo
result: partial
result_detail: "NDD_demo.m runs in Octave: loop pair 1684/209 similarity 0.6107 (NDD-P 0.7160) vs non-loop 0.255-0.304; rotated copies 0.85-0.97; [demo] RESULT: PASS; pair is below the paper's 0.65 threshold for 2-layer NDD; paper PR/F1 tables not reproduced (need full KITTI)"
fixes: Octave shims for pointCloud, pcdownsample gridAverage, pca, mean2; Windows data path in a generated copy of the demo; src/ added to path because Octave run() changes directory; gnuplot toolkit + fonts for headless figures; imwrite instead of print (no Ghostscript)
image_size: 660 MB
build_minutes: 2.5
work_minutes: 30
date: "2026-12-16"
---

## Summary

NDD is a MATLAB implementation of a hand-crafted global LiDAR descriptor (per-cell normal distribution entropy
and density score on a 20x60 polar grid, column-sum rotation alignment, correlation similarity). The repository
contains the MATLAB source, a demo on two bundled KITTI 08 scans and C++ headers only (no `.cpp`, no build
files). Everything runs in GNU Octave 6.4 in Docker with four small shims for MATLAB toolbox functions. The
upstream demo produces a loop-pair similarity of 0.6107 (distance 0.3893). Six non-loop KITTI 00 scans score
0.255-0.304 and yaw-rotated copies score 0.85-0.97, so the descriptor separates loop from non-loop and is
rotation invariant. The pair falls just below the paper's loop threshold of 0.65 for the 2-layer descriptor (the
1-scale NDD-P gives 0.716, above it). The similarity depends on the voxel-grid anchoring in the downsampling shim,
so MATLAB's exact number cannot be confirmed. The paper's PR curves and F1/EP tables need the full KITTI/MulRan/NCLT
sequences and were not reproduced. Result: partial.

## Repository

- `NDD_demo.m`: demo (KITTI 08 scans 1684 vs 209, N_s = 60, N_r = 20, range 80 m); prints `[sim dist]`, plots the descriptor.
- `src/NDD.m`, `NDD_P.m`, `corr_sim.m`, `corr_sim_P.m`, `readBin.m` (+ unused `indd.m`, `deg2utm.m`, `XY2Theta.m`).
- `cpp/include/NDD.h`, `nanoflann.hpp`, `KDTreeVectorOfVectorsAdaptor.h`, `tictoc.h`: declarations of an `NDDManager` class (Scan Context style) with no implementation; nothing to build.
- Toolbox needs: `pointCloud`, `pcdownsample` (Computer Vision), `pca` (Statistics), `mean2` (Image Processing).
- No Dockerfile, no ROS, no neural networks.

## Steps

1. Read the README, demo and sources. The C++ part is headers only, so the MATLAB demo is the only runnable path. The code is Octave-compatible apart from the toolbox functions.
2. Wrote `docker/octave_shims/`, appended to the end of the Octave path:
   - `pointCloud`: a struct with `Location`.
   - `pcdownsample(pc,'gridAverage',step)`: voxel grid anchored at the cloud minimum, mean point per voxel.
   - `pca`: covariance eigenvectors sorted by variance, with MATLAB's sign convention (largest-magnitude entry positive).
   - `mean2`.
3. `Dockerfile` on `ubuntu:22.04` with apt `octave`. Ran with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`. No compilation, so no parallel make jobs were needed (limit of 3 noted).
4. First run: `error: 'readBin' undefined`. Octave's `run()` changes into the script's folder, so the demo's relative `addpath(genpath('src'))` missed. Fix: `run_demo.m` adds `src/` itself, and the generated Linux copy of the demo gets an absolute data path. The upstream `'.\data\'` is replaced only in that copy, which is written to the output dir.
5. Second run: `ft_text_renderer: invalid bounding box, cannot render`. A headless `imagesc` with the gnuplot toolkit needs a font, so I added `fonts-freefont-otf`.
6. Third run: the demo printed `0.6107 0.3893`, then `print(..., '-dpng')` failed (`'gs' (Ghostscript) binary is required`). Replaced it with `imwrite(ind2rgb(...viridis...))` of the descriptor, using the same 0-6 colour range as `caxis`.
7. Checked against the paper (arXiv 2209.12513). There is no reference value for this pair. The loop threshold is similarity 0.65, which matches `DIST_THRES = 0.35` in `NDD.h`. The 2-layer result of 0.6107 is just below it.
8. Sensitivity check: adding one point to shift the voxel-grid anchor by 0.1/0.25/0.4/0.6 m gives loop similarity 0.628/0.607/0.608/0.535. MATLAB's own anchoring could therefore give a slightly different number.
9. Added a negative control: six KITTI 00 scans from the Patchwork++ repo (pinned commit `3e6903a`, fetched by `ADD`) and a rotation-invariance check. PASS requires the loop pair to beat every non-loop pair by 0.1 and every rotated copy to score above 0.65. Final run: PASS. It also works without `NDD_OUT` (temp dir) as non-root user `ndd`.

## Result

```
[demo] running NDD_demo.m (KITTI 08 scans 001684 vs 000209, N_s=60, N_r=20, range=80 m)
Elapsed time is 0.15243 seconds.
Elapsed time is 0.00678205 seconds.
   0.6107   0.3893
[demo] NDD descriptor size: [20 60 2] (rings x sectors x {entropy,score})
[demo] NDD   similarity 1684 vs 209 = 0.6107  distance = 0.3893
[demo] NDD-P (1-scale, score only) similarity 1684 vs 209 = 0.7160
[demo] paper threshold 0.65: NDD no loop, NDD-P loop
[demo] non-loop KITTI 00 000000.bin vs KITTI 08 1684/209: max similarity = 0.2551
...
[demo] non-loop KITTI 00 000005.bin vs KITTI 08 1684/209: max similarity = 0.3035
[demo] scan 1684 vs itself rotated  45 deg: similarity = 0.8530
[demo] scan 1684 vs itself rotated  90 deg: similarity = 0.9575
[demo] scan 1684 vs itself rotated 180 deg: similarity = 0.8958
[demo] scan 1684 vs itself rotated 270 deg: similarity = 0.9669
[demo] loop pair 0.6107 vs best non-loop 0.3035: separated = 1
[demo] rotated copies above 0.65: 1
[demo] descriptor image: /out/ndd_000209.png
[demo] RESULT: PASS
```

The descriptor image (entropy layer above the score layer, 40x60) looks as expected: the road corridor is empty and structure appears on both sides. One descriptor takes about 0.15 s in Octave, and matching takes about 7 ms.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zhouruihao1001__NDD.git
cd zhouruihao1001__NDD
docker build -t ndd .
docker run --rm ndd                                         # prints [demo] RESULT: PASS
mkdir -p out && chmod 777 out
docker run --rm -v "$PWD/out:/out" -e NDD_OUT=/out ndd      # keeps out/ndd_000209.png
```

## Limitations / notes

- MATLAB toolbox functions are replaced by Octave shims. The voxel-grid downsampling shim affects similarity values by several hundredths, so numbers may differ from MATLAB.
- The bundled reverse-loop pair scores 0.6107 with the 2-layer NDD, below the paper's loop threshold of 0.65. It is still well separated from non-loop scans, and the 1-scale NDD-P scores 0.716.
- The paper's PR curves, F1/EP tables (KITTI 00/02/05/06/07/08, MulRan, NCLT), timing tables and the NDD-LOAM integration were not reproduced. Those need full datasets and code that is not in the repo (no sequence evaluation script, no C++ implementation).
- The C++ headers (`cpp/include`) cannot be built: there is no implementation.
- The negative-control scans come from another repository (Patchwork++, KITTI 00) at a pinned commit.

## Reviewer note (2026-12-16)

Partial stands. The MATLAB demo runs in Octave only because we wrote stand-ins for the toolbox functions it calls (`pointCloud`, `pcdownsample`, `pca`). The bundled loop pair scores 0.611, below the paper's 0.65 loop threshold, and the score moves between 0.535 and 0.628 depending on the downsampling stand-in. The non-loop and rotation checks are our own, and the paper's PR/F1 tables were not reproduced.
