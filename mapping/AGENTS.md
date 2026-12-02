# Agent Instructions for the `mapping` Codebase

Instructions for coding agents: the container workflow, the benchmark build, its outputs and the evaluation scripts.
For the general development setup (formatting, docs, TBB, profiling), see [DEVELOPMENT.md](./DEVELOPMENT.md).

## Working in this Repository

Do all build, run, evaluation, pre-commit and git steps inside the `mapping-dev` Docker container.
File edits on the host are fine. Only the container has the pre-commit toolchain (clang-format).
The container runs git as root, so `.git` has root-owned files and host `git add` / `commit` fail. Do not `chown` `.git`.

### Container

1. Check it: `docker ps -a --filter name=mapping-dev --format '{{.Status}}'`.
2. If it exited, start it: `docker start mapping-dev`.
3. If it is missing, ask the user. `scripts/docker/mapping/run_image.sh <data-dir>` creates it interactively.

The container mounts the main checkout at `/ros2_ws/src/livo`. It forwards the host ssh-agent if `run_image.sh`
created it with `SSH_AUTH_SOCK` set.

### Git and pre-commit

In the main checkout, run git with `-w /ros2_ws/src/livo`. A worktree's `.git` file holds a host path that does not
exist in the container, so set `GIT_DIR` and `GIT_WORK_TREE`:

```bash
WT=.claude/worktrees/<name>
docker exec -w /ros2_ws/src/livo/$WT \
  -e GIT_DIR=/ros2_ws/src/livo/.git/worktrees/<name> \
  -e GIT_WORK_TREE=/ros2_ws/src/livo/$WT \
  mapping-dev git -c safe.directory='*' -c user.name=<name> -c user.email=<email> \
  commit -am "<msg>"
```

- Push the same way: `git push origin <branch>`.
- The pre-commit hook (clang-format) rewrites files as root. After each commit in the container, run
  `chown -R 1000:1000 /ros2_ws/src/livo/$WT/mapping` in the container. Only the worktree files, never `.git`.
- Never run `git worktree prune` or `git gc` in the container. The host gitdir paths do not exist there, so prune
  unregisters all worktrees. Remove a worktree on the host.

### Benchmark builds and runs

`mapping/cmake/build_info.cmake` reads the commit with `git rev-parse HEAD`. A build from a worktree records `commit: unknown`
in `run.yaml`, so build benchmarks from the main checkout. Commit in the worktree as usual.

1. Check that the main checkout is clean: `git status --short` in `/ros2_ws/src/livo`. Only `?? .claude/` is normal.
2. Detach it at the branch: `git switch --detach <branch>`.
3. Build into the benchmark spaces. Source `/ros2_ws/install` first, it holds `livox_ros_driver2`:

```bash
docker exec -w /ros2_ws mapping-dev bash -c "source /opt/ros/*/setup.bash && source install/setup.bash && \
  colcon build --symlink-install --packages-select mapping --build-base build_bench --install-base install_bench \
  --cmake-args -DMAPPING_BENCHMARKING=ON -DCMAKE_BUILD_TYPE=Release"
```

4. Run after `source /ros2_ws/install_bench/setup.bash`, with `--output-dir /ros2_ws/src/livo/benchmark_runs/<name>`.
   Then run `chown -R 1000:1000` on the run dir in the container.
5. Evaluate in the container with the container venv `mapping/scripts/.venv`. A venv made on the host does not work there.

Known problems:

- Give `--config` as an absolute path. A relative path fails with `YAML::BadFile`.
- For a config variant, copy the yaml to `/tmp/<name>.yaml` in the container and edit the copy.
  An edit to the tracked config makes `run.yaml` record `dirty: true`.
- `run.yaml` does not store the run command. Write it down in the report of the run.
- A run writes all files at the end. An empty run dir during a run is normal.

## Benchmark Build `MAPPING_BENCHMARKING`

The option `MAPPING_BENCHMARKING` (default `OFF`) compiles the benchmarking code in `src/mapping/benchmarking/`:
the run output directory, `TrajectoryRecorder`, the git build info, the keyframe telemetry
(call-point macros in `mapping/benchmarking/telemetry_macros.hpp`) and the linear system export.
The production binary has none of it. The first configure of a benchmark build needs network access: CMake fetches
[libnpy](https://github.com/llohse/libnpy) v1.1.0.

```bash
colcon build --symlink-install --packages-select mapping \
    --cmake-args -DMAPPING_BENCHMARKING=ON
```

The option is stored in the CMake cache. Switch back with `-DMAPPING_BENCHMARKING=OFF`,
or use separate `--build-base` / `--install-base` folders for benchmark and production builds.

In a benchmark build, bag mode writes one directory per run:

```bash
ros2 run mapping mapper --bag <bag_dir> --config <config.yaml> --output-dir <repo>/benchmark_runs/<name>
```

- `trajectory.tum`: keyframe poses (IMU frame) with absolute bag timestamps, readable by `evo`
- `telemetry.csv`: one row per keyframe that `track()` creates, also for keyframes that lose tracking, see below
- `clusters.csv`: one row per LiDAR cluster factor in the smoother before each update that marginalizes, see `ClusterSpanRow`
- `config.yaml`: the `MappingConfig` used by the run, serialized after loading. It holds the real values incl. defaults for missing keys, not the user file
- `run.yaml`: git commit and dirty flag, build type, inputs, timing and result counters, exit code,
  and the state of the linear system export with its exported / failed counters
- `linear_systems/`: only with `--export-linear-systems`, see below

The command exits with code 1 if `<dir>` exists and is not empty. In a production build `--output-dir` exits with code 1.
The git commit is read at every build, so build from the main checkout and move it with `git switch --detach <branch>`.
A build inside a worktree folder reports `unknown`. To keep runs inside the repo, put them under `<repo>/benchmark_runs/`. Git ignores this folder.

### Keyframe Telemetry

`telemetry.csv` holds one row per keyframe. The column `t` has the same value as the timestamp in `trajectory.tum`,
so a time on the error curve leads to exactly one telemetry row. Columns without a value are `nan`,
e.g. the IMU and backend columns of a keyframe with `lost_tracking=1`.
The schema and the meaning of each column are in `mapping/benchmarking/KeyframeTelemetry.hpp`.

The only call point is one line in `MappingSystem::track()`:

```cpp
BENCH_KEYFRAME_PROBE(idxKeyframe); // benchmark build only: records this keyframe's telemetry on scope exit
```

The macro creates a `benchmarking::KeyframeProbe`. Its constructor reads the values that the update overwrites,
its destructor runs on every exit of `track()` and collects the rest through the free functions in
`src/mapping/benchmarking/Instrumentation.cpp`. Do not add telemetry code to the SLAM components.

To add a column:

1. Add one line to `KF_TELEMETRY_FIELDS` in `KeyframeTelemetry.hpp`, e.g. `X(Real, my_value)`.
   Types: `Index`, `Flag`, `Real`, `Time`, `Stats` (6 columns `_n`, `_min`, `_max`, `_median`, `_mean`, `_std`).
2. Set `row.my_value` in `Instrumentation.cpp`. A `Stats` value comes from `makeStats(std::vector<double>)`.

The member, the CSV header and the CSV writer follow from the list.

### Linear System Export

`--export-linear-systems` writes the linearized system of the live iSAM2 graph after each smoother update.
It shows how strongly the LiDAR, IMU and prior factors push along a direction. It is off by default:

```bash
ros2 run mapping mapper --bag <bag_dir> --config <config.yaml> --output-dir <dir> --export-linear-systems
```

The flag takes no value. The command exits with code 1 without `--bag` or `--output-dir`, if temporal or extrinsic
calibration is enabled (the layout has no calibration variables), and in a production build.

Each update has one folder `<dir>/linear_systems/<kf>/`. Its name is the newest keyframe, padded to 6 digits.
With `K` keyframes in the window, `N = 15K`. All arrays are `float64` in C order, except `keyframes.npy` (`int64`):

| File | Shape | Content |
|---|---|---|
| `H.npy` | `(3, N, N)` | information matrix `A^T A` per group |
| `eta.npy` | `(3, N)` | information vector `A^T b` per group |
| `delta.npy` | `(N,)` | offset of the solver from the linearization point `theta` |
| `theta_pose.npy` | `(K, 4, 4)` | poses in `theta` |
| `theta_vel.npy` | `(K, 3)` | velocities in `theta` |
| `estimate_pose.npy` | `(K, 4, 4)` | current poses, `theta` retracted by `delta` |
| `keyframes.npy` | `(K,)` | keyframe indices, sorted |
| `timestamps.npy` | `(K,)` | keyframe times in bag time (seconds since the first bag message) |

Groups: 0 = LiDAR (`PointToPlaneFactor`), 1 = IMU (`CombinedImuFactor`), 2 = all other factors (priors, also the
marginalization priors of iSAM2). Variable order for the keyframe at position `k` (from 0):

| Variable | Indices |
|---|---|
| pose: rotation, then translation | `6k` to `6k+5` |
| velocity | `6K+3k` to `6K+3k+2` |
| bias: accelerometer, then gyroscope | `9K+6k` to `9K+6k+5` |

- The factors are linearized again at `theta`. iSAM2 may have used older rows if a plane changed in place before the
  update. The export cannot recover those rows.
- A folder has the suffix `.tmp` until all its files are complete. Ignore folders with this suffix.
- A failed export is logged and counted in `run.yaml`, and the SLAM run continues. A keyframe without a smoother
  update (e.g. lost tracking) counts as neither exported nor failed.
- Keyframe 0 has the placeholder timestamp `0.0`.
- A full window (`K = 15` with `sliding_window_size: 14`) needs about 1.2 MB, so exp14 needs about 390 MB.

The code is in `src/mapping/benchmarking/LinearSystemExport.cpp`, called from the destructor of `KeyframeProbe`.

### Evaluation Script

`scripts/evaluate_run.py` joins the trajectory error of a run to its telemetry. It uses its own venv, not the ROS
Python, and runs without a sourced ROS setup. Set up the venv once, from the repository root:

```bash
python3 -m venv mapping/scripts/.venv
mapping/scripts/.venv/bin/pip install -r mapping/scripts/requirements-eval.txt
```

Update an existing venv with the same `pip install` command, or delete and recreate it. `gtsam` and `numpy<2` are
new requirements. Keep both pins: `gtsam==4.2` crashed with NumPy 2, and `4.2a9` is the version of the installed C++
headers. The `gtsam` wheel includes its own GTSAM libraries and does not use the ones in the Docker image.

Run it on a run directory and a ground-truth TUM file:

```bash
mapping/scripts/.venv/bin/python mapping/scripts/evaluate_run.py benchmark_runs/<name> <ground_truth.txt>
```

Alignment: the first estimated pose is set to the first ground-truth pose. There is no least-squares fit. A fit on the
static start cannot fix the rotation.

Options: `--t-max-diff` (default 0.05 s, max. timestamp difference to match a ground-truth pose),
`--segment` (default 1 s, segment length of the relative error), `--threshold` (default 1 m),
`--gyro-bias-seconds` (default 2 s), `--static-end` (default: detected from the gyro rate), `--gyro-until` (default 14 s).

It writes into `<run dir>/eval/`:

- `errors.csv`: the telemetry with the error columns (`ape_*`, `rpe_*`), one row per keyframe.
  Keyframes without a matched pose (e.g. lost tracking) keep their row with `nan` errors
- `overview.png`: error curves on top, then one panel per stage (IMU, LiDAR frontend, geometry, backend).
  Red lines mark lost tracking, orange lines the recovery keyframe after it
- `gyro_consistency.yaml`: mean gyro gap for the static phase and for `t < --gyro-until`. The gyro gap
  (column `gyro_gap_deg`) is the angle between the estimated rotation from the previous keyframe and the rotation from
  the integrated raw gyro (bias = mean of the first `--gyro-bias-seconds`). The script reads the gyro from
  `input.bag` / `input.topic_imu` in `run.yaml`. If the bag is not readable at that path, the script prints a warning
  and writes the other files without the gyro gap

On stdout it prints the gyro gap means, the first time the absolute error passes `--threshold`, and the telemetry row at that time.
Plot title and summary show the commit, dirty flag and config name from `run.yaml`.
A run directory written from the container belongs to `root`. Give it to your user first
(`sudo chown -R $USER benchmark_runs/<name>`) so the script can create `eval/`.

The initialization keyframe `0` is not created by `track()`, so it has a pose in `trajectory.tum`
but no telemetry row. This is a known exception to "every `t` in `trajectory.tum` has a telemetry row".
The script reports it as one unmatched pose.

### Linear System Analysis

`scripts/analyze_linear_systems.py` reads the exported systems and compares the groups along test directions.
It uses the same venv. The full command for exp14, with all its periods:

```bash
mapping/scripts/.venv/bin/python mapping/scripts/analyze_linear_systems.py benchmark_runs/<name> \
    /data/slam/hilti22/ground_truth/exp14_basement_2_imu.txt \
    --control 5 12 --rest 25.1 31.4 --rest 40.4 48.6 --rest 66.6 73.8
```

All periods use **bag time** (seconds since the first bag message). `--control` and `--rest` can be used more than once.

| exp14 period | Bag time | Source |
|---|---|---|
| control | 5-12 s | before the drift starts, the tracking quality was **not** checked |
| rest 1 | 25.1-31.4 s | from the ground-truth speed |
| rest 2 | 40.4-48.6 s | from the ground-truth speed, a ground-truth gap (40.1-40.7 s) overlaps its start |
| rest 3 | 66.6-73.8 s | from the ground-truth speed |

The rest periods come from the ground-truth speed (below 0.05 m/s for at least 1 s). The ground-truth rotation can
still change by a few degrees, so check the printed rotation change. The script does not find periods itself.

It uses every update whose window is completely inside a period. Neighboring updates share most of their keyframes,
factors and priors, so **do not count them as independent**. Windows with different `K` are not directly comparable.

Directions, from the current estimate to a target:

- `rest_correction` (rest periods only): all poses to the estimated pose of the oldest keyframe, all velocities to zero
- `ramp_x`, `ramp_y`, `ramp_z` (all periods): a velocity error of 0.1 m/s along a world axis, and the positions that
  follow from it. Use them to compare the stiffness with the control. They are not a correction

For each group, with the gradient `g = H delta - eta`:

- push `-g^T d`: positive means toward the target. Also split into rotation, translation and velocity
- stiffness `d^T H d`

Both directions keep the pose of the oldest keyframe and all biases fixed. A prior on these variables can only push
through its velocity part, so a pose push of zero does not show that such a prior has no effect.

The balance is the norm of the summed gradients divided by the sum of their norms, per part of the state.
It is near zero when the export matches the solved system. `balance_push` is the same ratio for the pushes.
The script stops with an error if `theta` retracted by `delta` does not match `estimate_pose.npy`.
For the rest windows, it reports the largest ground-truth position and rotation change from the sample nearest to the
first keyframe, and marks windows that overlap a ground-truth gap.

It prints the summary tables and writes `<run dir>/eval/linear_systems.csv`, one row per update and direction.
First read the printed balance distribution of all updates. Then choose a limit and pass it as `--balance-limit`:
the script also prints how many updates it leaves out, and the summary without them. The limit applies to the four
gradient balance values, not to `balance_push`. The CSV always holds all updates.
