# CLAUDE.md

Guidance for working in this repository.

## What it is

GRIPS (ICRA 2018, "Gradient-Informed Path Smoothing for Wheeled Mobile Robots"): C++11 code that smooths the path of any
planner for a wheeled robot. Vertices are first moved away from obstacles along the gradient of the distance field, then
removed by short-cutting (Bellman-Ford on the vertices between unremovable nodes). MIT licence. No tests, no ROS.

## Build

Needs CMake, Eigen 3, OMPL about 1.3.1, Qt5 with Charts and SVG.

```
mkdir build && cd build && cmake .. -DCMAKE_CXX_FLAGS=-O2 && make
```

CMakeLists.txt sets no build type, so a plain `cmake ..` compiles without optimisation (slow distance field on 150x150 maps).

Targets, all without arguments and all ending in a Qt window: `benchmark` (Table I; steering, map type and radius are edited in
`mainBenchmark.cpp`), `grips_params` (Table II), `shortening_test` (Fig. 2), `showcase` (Fig. 3), `homotopy_test`, `visual_compare`.
Log files go to `log/`, relative to the working directory.

## Architecture

- `PostSmoothing.cpp`: the method. Parameters are static members of `base/PlannerSettings`.
- `base/Environment`: occupancy grid, map generators, brute-force distance field, collision test (bilinear distance <= 0.05).
- `base/PlannerUtils.hpp`: steering between vertices, collision test of steered paths, `updateAngles` (headings from the path).
- `planners/`: OMPL wrappers; `AbstractPlanner.hpp` holds the four baselines (B-spline, SimplifyMax, Shortcut, AnytimePS);
  `ThetaStar` uses `stl_thetastar.h`.
- `steer_functions/`: POSQ, Reeds-Shepp, Dubins, linear. The G1 clothoid steering is not released (`USE_G1`).
- `gui/PathEvaluation.cpp`: runs a planner and all smoothers, fills `PathStatistics`; `utils/Log` writes them as JSON.
- `metrics/`: path length, maximum curvature (circle through three points at least 0.3 m apart).

## Docker (replication, not upstream)

- `Dockerfile`: Ubuntu 18.04, OMPL 1.3.1 from source, non-root, `QT_QPA_PLATFORM=offscreen`.
- `docker/patch_sources.py`: changes made to the copy in the image (exit after saving a PNG, path dump, extra CMake target).
- `docker/driver/bench_driver.cpp`: `osrr_bench`, the loop of `mainBenchmark.cpp` for one map with arguments and fixed seeds.
- `docker/run_rows.sh`: rows of Table I; `docker/evaluate.py`: tables, comparison with the paper, independent check.
- `docker/run_demo.sh`: default command, prints `[demo] RESULT: PASS|FAIL`.

```
docker build -t osrr/eric-heiden__grips:demo .
docker run --rm --init osrr/eric-heiden__grips:demo
```
