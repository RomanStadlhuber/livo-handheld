# Agent Instructions for the `mapping` Codebase

General setup (formatting, docs, TBB, profiling): [DEVELOPMENT.md](./DEVELOPMENT.md).

## Working in this Repository

Do all build, run, evaluation, pre-commit and git steps inside the `mapping-dev` Docker container. File edits on the
host are fine. The container runs git as root, so host `git add` / `commit` fail. Do not `chown` `.git`.

- Check the container: `docker ps -a --filter name=mapping-dev --format '{{.Status}}'`. If it exited, `docker start mapping-dev`.
  If it is missing, ask the user (`scripts/docker/mapping/run_image.sh <data-dir>` creates it interactively).
- The container mounts the main checkout at `/ros2_ws/src/livo`.

### Git and pre-commit

In the main checkout, use `-w /ros2_ws/src/livo`. A worktree's `.git` file holds a host path, so set `GIT_DIR` and
`GIT_WORK_TREE`:

```bash
WT=.claude/worktrees/<name>
docker exec -w /ros2_ws/src/livo/$WT \
  -e GIT_DIR=/ros2_ws/src/livo/.git/worktrees/<name> \
  -e GIT_WORK_TREE=/ros2_ws/src/livo/$WT \
  mapping-dev git -c safe.directory='*' -c user.name=<name> -c user.email=<email> \
  commit -am "<msg>"
```

- Push the same way: `git push origin <branch>`. The container has the host ssh-agent only if `run_image.sh` created it
  with `SSH_AUTH_SOCK` set. If the push fails, push from the host over HTTPS.
- The pre-commit hook (clang-format) rewrites files as root. After each commit, run
  `chown -R 1000:1000 /ros2_ws/src/livo/$WT/mapping` in the container. Never on `.git`.
- Never run `git worktree prune` or `git gc` in the container. It unregisters all host worktrees.

### Benchmark builds and runs

A build from a worktree records `commit: unknown` in `run.yaml` (`cmake/build_info.cmake`). Build benchmarks from
the main checkout. Commit in the worktree as usual.

1. Check that the main checkout is clean: `git status --short`. Only `?? .claude/` is normal.
2. Detach it at the branch: `git switch --detach <branch>`.
3. Build. Source `/ros2_ws/install` first, it holds `livox_ros_driver2`:

```bash
docker exec -w /ros2_ws mapping-dev bash -c "source /opt/ros/*/setup.bash && source install/setup.bash && \
  colcon build --symlink-install --packages-select mapping --build-base build_bench --install-base install_bench \
  --cmake-args -DMAPPING_BENCHMARKING=ON -DCMAKE_BUILD_TYPE=Release"
```

4. Run after `source /ros2_ws/install_bench/setup.bash`:
   `ros2 run mapping mapper --bag <bag> --config <abs path> --output-dir /ros2_ws/src/livo/benchmark_runs/<name>`.
   Then `chown -R 1000:1000` the run dir in the container, or the scripts cannot write `eval/`.

Known problems:

- The first configure fetches libnpy, so it needs network access.
- The CMake cache keeps `MAPPING_BENCHMARKING`. Use separate build and install bases for production builds.
- Give `--config` as an absolute path. A relative path fails with `YAML::BadFile`.
- For a config variant, edit a copy in `/tmp`. An edit to the tracked config makes `run.yaml` record `dirty: true`.
- `run.yaml` does not store the run command. Write it down in the report of the run.
- `--output-dir` exits with code 1 if the dir is not empty. A run writes all files at the end.

## Benchmark Outputs

A run dir holds `trajectory.tum`, `telemetry.csv`, `config.yaml` (loaded config incl. defaults) and `run.yaml`
(commit, inputs, counters, exit code). `--export-clusters` adds `clusters.csv` (large) and `--export-linear-systems`
adds `linear_systems/`.

### Keyframe Telemetry

- Schema, column types and how to add a column: `KF_TELEMETRY_FIELDS` in `benchmarking/KeyframeTelemetry.hpp`.
  Set the new value in `src/mapping/benchmarking/Instrumentation.cpp`.
- The only call point is `BENCH_KEYFRAME_PROBE` in `MappingSystem::track()`. Do not add telemetry code to the SLAM components.
- Keyframe `0` is not created by `track()`. It has a pose in `trajectory.tum` but no telemetry row.

### Linear System Export

`--export-linear-systems` writes `linear_systems/<kf, 6 digits>/` after each smoother update. Files, shapes, groups
and variable order are in `benchmarking/LinearSystemExport.hpp`.

- Exits with code 1 without `--bag` / `--output-dir`, with temporal or extrinsic calibration, or in a production build.
- The factors are linearized again at `theta`. Rows that iSAM2 used before a plane changed in place are lost.
- Ignore folders with the suffix `.tmp`. They are not complete.
- A failed export is counted in `run.yaml` and the run continues. A keyframe without an update is in neither counter.
- Keyframe 0 has the timestamp of the last static IMU sample, where the first IMU factor starts.

## Evaluation Scripts

Both scripts run from the venv `mapping/scripts/.venv`, without ROS. Create it in the container. A host venv does not work there:

```bash
python3 -m venv mapping/scripts/.venv
mapping/scripts/.venv/bin/pip install -r mapping/scripts/requirements-eval.txt
```

Keep the pins `numpy<2` (`gtsam==4.2` crashed with NumPy 2) and `gtsam==4.2a9` (the version of the C++ headers).
Outputs and options: the docstring and `--help` of each script.

### `evaluate_run.py`

```bash
mapping/scripts/.venv/bin/python mapping/scripts/evaluate_run.py benchmark_runs/<name> <ground_truth.txt>
```

The alignment sets the first pose to the first ground-truth pose. There is no least-squares fit, because a fit on the
static start cannot fix the rotation. Keyframe `0` has no telemetry row, so the script prints one "no telemetry row"
warning for it.

### `analyze_linear_systems.py`

The command for exp14. All periods are in bag time:

```bash
mapping/scripts/.venv/bin/python mapping/scripts/analyze_linear_systems.py benchmark_runs/<name> \
    /data/slam/hilti22/ground_truth/exp14_basement_2_imu.txt \
    --control 5 12 --rest 25.1 31.4 --rest 40.4 48.6 --rest 66.6 73.8
```

- The rest periods come from the ground-truth speed (below 0.05 m/s for at least 1 s). Check the printed rotation change.
- Rest 2 overlaps a ground-truth gap (40.1-40.7 s).
- The tracking quality of the control period (5-12 s) was **not** checked.
- Neighboring updates are not independent. Windows with different `K` are not directly comparable.
- The directions keep the oldest pose and all biases fixed. A pose push of zero does not show that a prior on these
  variables has no effect.
- `--balance-limit`: first read the printed balance distribution of all updates, then choose the limit.
  It does not apply to `balance_push`. The CSV always holds all updates.
