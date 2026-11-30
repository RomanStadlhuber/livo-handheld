#!/usr/bin/env python3
"""Compare how the LiDAR, IMU and prior factors push along a test direction in the exported iSAM2 systems.

Reads `run.yaml` and `linear_systems/` from a run directory (benchmark build, `--export-linear-systems`) and a
ground-truth TUM file. The layout of the exported files is in `mapping/benchmarking/LinearSystemExport.hpp`.

All periods are in bag time (seconds since the first bag message). An update is used only if all keyframes of its
window are inside the period. Neighboring updates share most of their keyframes, factors and priors, so they are
not independent.

For each update and test direction `d` (from the current estimate to a target):
- gradient per group `g = H delta - eta`
- push per group `-g^T d`, positive: the group pushes along `d`
- stiffness per group `d^T H d`

Directions:
- `rest_correction` (rest periods only): all poses to the estimated pose of the oldest keyframe, all velocities to zero
- `ramp_x`, `ramp_y`, `ramp_z` (all periods): a velocity error of 0.1 m/s along a world axis and the positions that
  follow from it. This is not a correction, only its stiffness is meant for the comparison with the control

The ground truth is only used to check the rest windows, not for the directions.

Writes `<run dir>/eval/linear_systems.csv` (one row per update and direction) and prints the summary tables.
Runs from the venv in `mapping/scripts/.venv`, see `mapping/DEVELOPMENT.md`. Imports no ROS packages.
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import gtsam
import numpy as np
import pandas as pd
import yaml
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

GROUPS = ["lidar", "imu", "prior"]
# parts of the state, the bias part of the directions is zero
PARTS = ["rot", "trans", "vel", "bias"]
RAMP_SPEED = 0.1  # [m/s]
# max. difference between `theta + delta` and the exported estimate, per entry of the 4x4 pose matrix
POSE_CHECK_TOLERANCE = 1e-9
SYMMETRY_TOLERANCE = 1e-9
# a ground-truth step longer than this many median steps is a gap
GAP_FACTOR = 2.5

BALANCE_GRAD = [f"balance_grad_{part}" for part in PARTS]
BALANCE = BALANCE_GRAD + ["balance_push"]


@dataclass(frozen=True)
class Period:
    kind: str  # "control" or "rest"
    start: float
    end: float

    @property
    def label(self) -> str:
        return f"{self.kind} {self.start:g}-{self.end:g} s"


@dataclass
class System:
    """The exported system of one smoother update."""

    keyframes: np.ndarray
    timestamps: np.ndarray
    H: np.ndarray
    eta: np.ndarray
    delta: np.ndarray
    theta_pose: np.ndarray
    theta_vel: np.ndarray
    estimate_pose: np.ndarray

    @property
    def num_keyframes(self) -> int:
        return len(self.keyframes)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run_dir", type=Path, help="run directory with run.yaml and linear_systems/")
    parser.add_argument("ground_truth", type=Path, help="ground-truth trajectory in TUM format")
    for kind, text in [("control", "before the drift"), ("rest", "ground truth at rest")]:
        parser.add_argument(
            f"--{kind}",
            type=float,
            nargs=2,
            metavar=("START", "END"),
            action="append",
            default=[],
            help=f"period in bag time [s], {text}, can be used more than once",
        )
    parser.add_argument(
        "--balance-limit",
        type=float,
        default=None,
        help="also print the summary for the updates with all gradient balance values (rot, trans, vel, bias) at or "
        "below this limit. Choose it from the printed distribution of all updates. The CSV always has all updates",
    )
    args = parser.parse_args()
    args.periods = [Period("control", *p) for p in args.control] + [Period("rest", *p) for p in args.rest]
    if not args.periods:
        parser.error("at least one --control or --rest period is required")
    for period in args.periods:
        if not period.start < period.end:
            parser.error(f"the start must be before the end: {period.label}")
    return args


def load_bag_start(run_dir: Path) -> float:
    with open(run_dir / "run.yaml") as f:
        return float(yaml.safe_load(f)["time"]["bag_start"])


def find_folders(run_dir: Path) -> list[Path]:
    """All complete exports, sorted by keyframe. Temporary folders do not have a numeric name."""
    root = run_dir / "linear_systems"
    if not root.is_dir():
        sys.exit(f"error: {root} not found, run with --export-linear-systems")
    folders = [p for p in root.iterdir() if p.is_dir() and re.fullmatch(r"[0-9]{6,}", p.name)]
    return sorted(folders, key=lambda p: int(p.name))


def part_indices(num_keyframes: int) -> dict[str, np.ndarray]:
    """Indices of each part in the stacked vector, see `LinearSystemExport.hpp`."""
    k = num_keyframes
    poses = np.arange(6 * k).reshape(k, 6)
    return {
        "rot": poses[:, :3].ravel(),
        "trans": poses[:, 3:].ravel(),
        "vel": np.arange(6 * k, 9 * k),
        "bias": np.arange(9 * k, 15 * k),
    }


def load_system(folder: Path) -> System:
    names = System.__dataclass_fields__
    system = System(**{name: np.load(folder / f"{name}.npy") for name in names})
    k = system.num_keyframes
    n = 15 * k
    shapes = {
        "keyframes": (k,),
        "timestamps": (k,),
        "H": (3, n, n),
        "eta": (3, n),
        "delta": (n,),
        "theta_pose": (k, 4, 4),
        "theta_vel": (k, 3),
        "estimate_pose": (k, 4, 4),
    }
    for name, shape in shapes.items():
        array = getattr(system, name)
        dtype = np.int64 if name == "keyframes" else np.float64
        if array.shape != shape or array.dtype != dtype:
            raise ValueError(f"{folder / name}.npy: got {array.dtype} {array.shape}, expected {dtype} {shape}")
        if not np.isfinite(array).all():
            raise ValueError(f"{folder / name}.npy: not all values are finite")
    for group, matrix in zip(GROUPS, system.H):
        if np.abs(matrix - matrix.T).max() > SYMMETRY_TOLERANCE * np.abs(matrix).max():
            raise ValueError(f"{folder}: H of group '{group}' is not symmetric")
    return system


def check_poses(folder: Path, system: System) -> None:
    """`theta + delta` must be the exported estimate, this also finds a wrong variable order or memory order."""
    for k in range(system.num_keyframes):
        pose = gtsam.Pose3(system.theta_pose[k]).retract(system.delta[6 * k : 6 * k + 6])
        error = np.abs(pose.matrix() - system.estimate_pose[k]).max()
        if not error <= POSE_CHECK_TOLERANCE:
            raise ValueError(
                f"{folder}: pose check failed for keyframe {system.keyframes[k]}, theta + delta differs from "
                f"estimate_pose by {error:.3g} (tolerance {POSE_CHECK_TOLERANCE:g})"
            )


def build_direction(system: System, target_pose: list[gtsam.Pose3], target_vel: np.ndarray) -> np.ndarray:
    """Change from the current estimate to the target, in the same order as `delta`. The bias part is zero."""
    num = system.num_keyframes
    d = np.zeros(15 * num)
    for k in range(num):
        pose = slice(6 * k, 6 * k + 6)
        d[pose] = gtsam.Pose3(system.theta_pose[k]).localCoordinates(target_pose[k]) - system.delta[pose]
    vel = slice(6 * num, 9 * num)
    d[vel] = (target_vel - estimated_velocities(system)).ravel()
    return d


def estimated_velocities(system: System) -> np.ndarray:
    num = system.num_keyframes
    return system.theta_vel + system.delta[6 * num : 9 * num].reshape(num, 3)


def build_directions(system: System, period: Period) -> dict[str, np.ndarray]:
    poses = [gtsam.Pose3(matrix) for matrix in system.estimate_pose]
    directions = {}
    if period.kind == "rest":
        directions["rest_correction"] = build_direction(
            system, [poses[0]] * len(poses), np.zeros((len(poses), 3))
        )
    dt = system.timestamps - system.timestamps[0]
    for i, name in enumerate(["ramp_x", "ramp_y", "ramp_z"]):
        velocity = RAMP_SPEED * np.eye(3)[i]
        target = [
            gtsam.Pose3(pose.rotation(), pose.translation() + velocity * t) for pose, t in zip(poses, dt)
        ]
        directions[name] = build_direction(system, target, estimated_velocities(system) + velocity)
    return directions


def ratio(numerator: float, denominator: float) -> float:
    return numerator / denominator if denominator > 0 else np.nan


def analyze_update(system: System, directions: dict[str, np.ndarray]) -> list[dict]:
    """One result row per direction."""
    parts = part_indices(system.num_keyframes)
    gradients = system.H @ system.delta - system.eta  # (3, N)
    common = {}
    for part, idx in parts.items():
        norms = np.linalg.norm(gradients[:, idx], axis=1)
        common |= {f"grad_{group}_{part}": norm for group, norm in zip(GROUPS, norms)}
        common[f"balance_grad_{part}"] = ratio(np.linalg.norm(gradients[:, idx].sum(axis=0)), norms.sum())

    rows = []
    for name, d in directions.items():
        pushes = -gradients @ d
        row = {"direction": name}
        for i, group in enumerate(GROUPS):
            row[f"push_{group}"] = pushes[i]
            for part in ["rot", "trans", "vel"]:
                row[f"push_{group}_{part}"] = -gradients[i, parts[part]] @ d[parts[part]]
            row[f"stiffness_{group}"] = d @ system.H[i] @ d
        row["balance_push"] = ratio(abs(pushes.sum()), np.abs(pushes).sum())
        rows.append(row | common)
    return rows


class GroundTruth:
    """Ground-truth motion in bag time. Not aligned to the estimate, only changes inside a window are used."""

    def __init__(self, trajectory: PoseTrajectory3D, bag_start: float):
        self.t = trajectory.timestamps - bag_start
        self.poses = [gtsam.Pose3(np.asarray(matrix)) for matrix in trajectory.poses_se3]
        steps = np.diff(self.t)
        after = np.flatnonzero(steps > GAP_FACTOR * np.median(steps))
        # before the first and after the last sample there is no ground truth either
        self.gaps = [(-np.inf, self.t[0]), *zip(self.t[after], self.t[after + 1]), (self.t[-1], np.inf)]

    def nearest(self, t: float) -> int:
        return int(np.abs(self.t - t).argmin())

    def check_window(self, t_first: float, t_last: float) -> dict:
        """Largest change from the sample nearest to the first keyframe, over all samples in the window."""
        first, last = self.nearest(t_first), self.nearest(t_last)
        changes = [self.poses[first].between(pose) for pose in self.poses[first : last + 1]]
        return {
            "gt_max_trans": max(np.linalg.norm(change.translation()) for change in changes),
            "gt_max_rot_deg": max(
                np.degrees(np.linalg.norm(gtsam.Rot3.Logmap(change.rotation()))) for change in changes
            ),
            "gt_gap": int(any(start < t_last and end > t_first for start, end in self.gaps)),
        }


def analyze(args: argparse.Namespace) -> pd.DataFrame:
    gt_trajectory = file_interface.read_tum_trajectory_file(str(args.ground_truth))
    ground_truth = GroundTruth(gt_trajectory, load_bag_start(args.run_dir))
    rows = []
    for folder in find_folders(args.run_dir):
        timestamps = np.load(folder / "timestamps.npy")
        keyframes = np.load(folder / "keyframes.npy")
        periods = [p for p in args.periods if p.start <= timestamps.min() and timestamps.max() <= p.end]
        if not periods:
            continue
        system = load_system(folder)
        if keyframes[-1] != int(folder.name):
            raise ValueError(f"{folder}: the newest keyframe is {keyframes[-1]}")
        check_poses(folder, system)
        for period in periods:
            info = {
                "period": period.kind,
                "period_start": period.start,
                "period_end": period.end,
                "kf": keyframes[-1],
                "K": system.num_keyframes,
                "t_first": timestamps.min(),
                "t_last": timestamps.max(),
            }
            check = (
                ground_truth.check_window(timestamps.min(), timestamps.max())
                if period.kind == "rest"
                else {"gt_max_trans": np.nan, "gt_max_rot_deg": np.nan, "gt_gap": np.nan}
            )
            rows += [info | check | row for row in analyze_update(system, build_directions(system, period))]
    return pd.DataFrame(rows)


def select_period(df: pd.DataFrame, period: Period) -> pd.DataFrame:
    if df.empty:
        return df
    return df[
        (df["period"] == period.kind) & (df["period_start"] == period.start) & (df["period_end"] == period.end)
    ]


def print_table(rows: list[dict]) -> None:
    print(pd.DataFrame(rows).to_string(index=False, float_format=lambda v: f"{v:.3g}"))


def print_updates(df: pd.DataFrame, periods: list[Period]) -> None:
    """Number of updates, `K` values and the ground-truth check of each period."""
    print("\n# Updates per period (neighboring updates overlap, they are not independent)")
    rows = []
    for period in periods:
        updates = select_period(df, period)
        row = {"period": period.kind, "start": period.start, "end": period.end, "updates": 0, "K": "-"}
        if not updates.empty:
            updates = updates.drop_duplicates("kf")
            counts = updates["K"].value_counts().sort_index()
            row["updates"] = len(updates)
            row["K"] = ", ".join(f"{k} ({n}x)" for k, n in counts.items())
            if period.kind == "rest":
                row["gt_max_trans [m]"] = updates["gt_max_trans"].max()
                row["gt_max_rot [deg]"] = updates["gt_max_rot_deg"].max()
                row["windows with gt gap"] = str(int(updates["gt_gap"].sum()))
        rows.append(row)
    print_table(rows)


def print_balance(df: pd.DataFrame, periods: list[Period]) -> None:
    """Distribution of the balance values over all updates, to choose `--balance-limit` from."""
    print("\n# Balance of all updates (0: the groups cancel, 1: no cancellation)")
    rows = []
    for period in periods:
        selected = select_period(df, period)
        if selected.empty:
            continue
        values = {name: selected.drop_duplicates("kf")[name] for name in BALANCE_GRAD}
        values |= {f"balance_push {name}": sub["balance_push"] for name, sub in selected.groupby("direction")}
        for name, column in values.items():
            quantiles = column.quantile([0.0, 0.5, 0.9, 1.0]).to_numpy()
            rows.append({"period": period.label, "value": name}
                        | dict(zip(["min", "median", "p90", "max"], quantiles)))
    if rows:
        print_table(rows)


def print_summary(df: pd.DataFrame, periods: list[Period]) -> None:
    for period in periods:
        selected = select_period(df, period)
        if selected.empty:
            print(f"\n## {period.label}: 0 updates")
            continue
        for direction, sub in selected.groupby("direction", sort=False):
            k_values = ", ".join(str(k) for k in sorted(sub["K"].unique()))
            print(f"\n## {period.label}, {direction}: {len(sub)} updates, K = {k_values}")
            rows = []
            for group in GROUPS:
                row = {"group": group}
                for name in ["", "_rot", "_trans", "_vel"]:
                    row[f"push{name}"] = sub[f"push_{group}{name}"].median()
                row["stiffness"] = sub[f"stiffness_{group}"].median()
                if direction == "rest_correction":
                    row["push > 0"] = f"{int((sub[f'push_{group}'] > 0).sum())}/{len(sub)}"
                rows.append(row)
            print_table(rows)
            print("balance (median): " + ", ".join(f"{n[len('balance_'):]} {sub[n].median():.3g}" for n in BALANCE))


def main() -> int:
    args = parse_args()
    df = analyze(args)
    print_updates(df, args.periods)
    print_balance(df, args.periods)
    print("\n# Summary of all updates (medians)")
    print_summary(df, args.periods)

    if args.balance_limit is not None and not df.empty:
        # `not <=` would also drop nan: a part without any gradient has no balance value and is not a failure
        keep = ~(df[BALANCE_GRAD] > args.balance_limit).any(axis=1)
        print(f"\n# Summary of the updates with all gradient balance values <= {args.balance_limit:g} (medians)")
        for period in args.periods:
            total = select_period(df, period)["kf"].nunique()
            left = select_period(df[keep], period)["kf"].nunique()
            print(f"{period.label}: {total - left} of {total} updates left out")
        print_summary(df[keep], args.periods)

    if df.empty:
        print("\nno update matches a period, no CSV written", file=sys.stderr)
        return 1
    out = args.run_dir / "eval" / "linear_systems.csv"
    out.parent.mkdir(exist_ok=True)
    df.to_csv(out, index=False)
    print(f"\nwrote {len(df)} rows to {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
