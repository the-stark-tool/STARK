"""Plot CapSel results across all attack angles.

Usage:
    python plot_sweep_distributions.py [output_root] [plot_directory] [--all-completed]

Defaults:
    output_root    = output/sweeps (when present), otherwise output
    plot_directory = <output_root>/sweep_plots

All selected conditions must share the same saved nominal runs. Spoof distance
sweeps add one curve per distance and an angle-by-distance outcome heatmap.
"""

import argparse
from filecmp import cmp
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import pandas as pd

from simulation_metrics import counted_crash_avoidances


FIGURE_DPI = 150
ANGLE_TICKS = [0.0, 2.5, 5.0, 7.5, 10.0, 12.5, 15.0, 17.5, 20.0]
NOMINAL_COLOR = "#2E7D32"
ATTACK_STYLES = {
    "spoof": ("Spoof", "#D97706"),
    "removal": ("Removal", "#C62828"),
}


def configure_style() -> None:
    """Use one clear style for all sweep plots."""
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 10,
            "axes.titlesize": 12,
            "axes.titleweight": "bold",
            "axes.labelsize": 11,
            "axes.grid": True,
            "grid.color": "#E0E0E0",
            "axes.spines.top": False,
            "axes.spines.right": False,
            "legend.frameon": False,
            "figure.dpi": FIGURE_DPI,
            "savefig.dpi": FIGURE_DPI,
            "savefig.bbox": "tight",
        }
    )


def first_event_step(frame: pd.DataFrame, column: str) -> pd.Series:
    """Return the first true step for each run."""
    events = frame[frame[column] > 0.5]
    return events.groupby("run")["step"].min()


def summarize_runs(path: Path) -> tuple[pd.DataFrame, float]:
    """Read one run file and return one row for each run."""
    available_columns = pd.read_csv(path, nrows=0).columns
    columns = [
        "run",
        "step",
        "ego_y",
        "oncoming_ttc",
        "crash",
        "attack_success",
        "controller_mode",
        "overtake_complete",
        "abort_count",
    ]
    if "attack_attempted" in available_columns:
        columns.append("attack_attempted")
    if "crash_avoidance_count" in available_columns:
        columns.append("crash_avoidance_count")
    frame = pd.read_csv(path, usecols=columns)
    frame["crash_avoidance_count"] = counted_crash_avoidances(frame)
    grouped = frame.groupby("run")
    runs = grouped.agg(
        crash=("crash", "max"),
        abort_count=("abort_count", "max"),
        overtake_complete=("overtake_complete", "max"),
        crash_avoidance_count=("crash_avoidance_count", "max"),
    )
    runs["abort"] = (runs["abort_count"] > 0.5).astype(float)
    runs["crash_avoidance"] = (runs["crash_avoidance_count"] > 0.5).astype(float)
    prior_crash = grouped["crash"].transform(lambda values: values.cummax().shift(fill_value=0.0))
    before_collision = frame[prior_crash < 0.5]
    runs["abort_before_crash"] = (
        before_collision.groupby("run")["abort_count"].max().reindex(runs.index) > 0.5
    ).astype(float)
    runs["crash_free_completion"] = (
        (runs["crash"] < 0.5) & (runs["overtake_complete"] > 0.5)
    ).astype(float)

    move_left = frame.assign(move_left=(frame["controller_mode"] == 1.0).astype(float))
    runs["first_overtake_step"] = first_event_step(move_left, "move_left")
    runs["completion_step"] = first_event_step(frame, "overtake_complete")

    # The emergency shoulder is separate from the oncoming traffic lane.
    left_lane = frame[(frame["ego_y"] >= 5.0) & (frame["ego_y"] <= 8.0)]
    runs["minimum_left_lane_ttc"] = left_lane.groupby("run")["oncoming_ttc"].min()

    if "attack_attempted" in frame:
        attempts = frame[frame["attack_attempted"] > 0.5]
        observed_attack_rate = (
            float(attempts["attack_success"].mean()) if not attempts.empty else 0.0
        )
    else:
        observed_attack_rate = float(frame["attack_success"].mean())
    return runs.reset_index(), observed_attack_rate


def read_scenario_start(path: Path) -> dict[str, float]:
    """Read the initial positions and speeds for one result folder."""
    header = pd.read_csv(path, nrows=0).columns
    oncoming_columns = sorted(
        (
            column
            for column in header
            if column.startswith("oncoming_") and column.endswith("_x")
        ),
        key=lambda column: int(column.split("_")[1]),
    )
    columns = [
        "ego_x",
        "ego_y",
        "ego_speed",
        "lead_x",
        "lead_y",
        "lead_speed",
        *oncoming_columns,
    ]
    if "oncoming_spawn_timer" in header:
        columns.append("oncoming_spawn_timer")
    first_row = pd.read_csv(path, usecols=columns, nrows=1).iloc[0]
    return {f"initial_{column}": float(first_row[column]) for column in columns}


def read_spoof_distance(summary: pd.Series) -> float | None:
    value = summary.get("spoof_distance")
    return float(value) if pd.notna(value) else None


def find_sweep_summaries(output_root: Path, *, include_all_completed: bool = False) -> list[Path]:
    """Select the newest complete sweep for each attack below the root."""
    batches: dict[str, dict[Path, list[tuple[Path, float, float | None]]]] = {
        attack: {} for attack in ATTACK_STYLES
    }
    manifests = {}

    for summary_path in sorted(output_root.rglob("attack_summary.csv")):
        result_directory = summary_path.parent
        attacked_path = result_directory / "runs_attacked.csv"
        nominal_path = result_directory / "runs_nominal.csv"
        if not attacked_path.exists() or not nominal_path.exists():
            print(f"Skip incomplete result folder: {result_directory}")
            continue

        summary = pd.read_csv(summary_path).iloc[0]
        attack = str(summary["attack"]).lower()
        if attack not in ATTACK_STYLES:
            continue
        angle = float(summary["attacker_bearing_degrees"])
        distance = read_spoof_distance(summary)
        batch_directory = result_directory.parent
        grid_directory = batch_directory.parent
        manifest = grid_directory / "sweep_manifest.csv"
        if manifest.exists():
            # These totals are written only after both run CSVs finish exporting.
            if not (result_directory / "crash_count.txt").exists() or not (
                result_directory / "crash_avoidance_count.txt"
            ).exists():
                print(f"Skip unfinished distance-sweep result folder: {result_directory}")
                continue
            batch_directory = grid_directory
            if batch_directory not in manifests:
                entries = pd.read_csv(manifest)
                manifests[batch_directory] = set(zip(
                    entries["attacker_bearing_degrees"], entries["spoof_distance"]
                ))
            if not include_all_completed and (angle, distance) not in manifests[batch_directory]:
                continue
        batches[attack].setdefault(batch_directory, []).append((summary_path, angle, distance))

    selected = []
    expected_angles = set(ANGLE_TICKS)
    for attack in ATTACK_STYLES:
        attack_batches = batches[attack]
        if not attack_batches:
            continue

        complete_batches = {
            directory: summaries
            for directory, summaries in attack_batches.items()
            if (
                all(
                    {angle for _, angle, value in summaries if value == distance} == expected_angles
                    for distance in {value for _, _, value in summaries}
                )
                if directory in manifests and include_all_completed else
                {(angle, distance) for _, angle, distance in summaries} == manifests[directory]
                if directory in manifests else
                {angle for _, angle, _ in summaries} == expected_angles
            )
        }
        candidates = complete_batches or attack_batches
        chosen_directory, chosen_summaries = max(
            candidates.items(),
            key=lambda item: max(path.stat().st_mtime for path, _, _ in item[1]),
        )
        if len(attack_batches) > 1:
            completeness = "complete " if complete_batches else ""
            print(f"Using newest {completeness}{attack} sweep: {chosen_directory}")
        if chosen_directory in manifests and chosen_directory not in complete_batches:
            print(f"Warning: distance sweep is incomplete: {chosen_directory}")
        selected.extend(path for path, _, _ in chosen_summaries)

    return sorted(selected)


def require_shared_nominal_runs(summary_paths: list[Path]) -> None:
    """Reject comparisons whose conditions use different nominal trajectories."""
    if not summary_paths:
        return

    reference = summary_paths[0].with_name("runs_nominal.csv")
    for summary_path in summary_paths[1:]:
        candidate = summary_path.with_name("runs_nominal.csv")
        if not cmp(reference, candidate, shallow=False):
            raise ValueError(
                "Selected conditions have different saved nominal runs:\n"
                f"  {reference.resolve()}\n"
                f"  {candidate.resolve()}\n"
                "Use sweeps generated with the same explicit --seed, controller version, "
                "and run settings, or plot each sweep separately."
            )


def load_sweep(
    output_root: Path, *, include_all_completed: bool = False,
) -> tuple[pd.DataFrame, pd.DataFrame]:
    """Read all spoof and removal result folders below the supplied root."""
    condition_rows = []
    run_frames = []

    summary_paths = find_sweep_summaries(output_root, include_all_completed=include_all_completed)
    require_shared_nominal_runs(summary_paths)
    # All selected nominal CSVs are identical; summarize the reference only once.
    nominal_reference = summarize_runs(summary_paths[0].with_name("runs_nominal.csv"))[0] if summary_paths else None
    for summary_path in summary_paths:
        result_directory = summary_path.parent
        attacked_path = result_directory / "runs_attacked.csv"

        attack_summary = pd.read_csv(summary_path).iloc[0]
        attack = str(attack_summary["attack"]).lower()
        if attack not in ATTACK_STYLES:
            continue
        angle = float(attack_summary["attacker_bearing_degrees"])
        success_probability = float(attack_summary["success_probability"])
        spoof_distance = read_spoof_distance(attack_summary)

        attacked_runs, observed_rate = summarize_runs(attacked_path)
        nominal_runs = nominal_reference.copy()
        scenario_start = read_scenario_start(attacked_path)

        for condition, runs in (("attacked", attacked_runs), ("nominal", nominal_runs)):
            runs["attack"] = attack
            runs["angle_degrees"] = angle
            runs["condition"] = condition
            runs["spoof_distance"] = spoof_distance
            run_frames.append(runs)

        condition_rows.append(
            {
                "attack": attack,
                "angle_degrees": angle,
                "success_probability": success_probability,
                "observed_attack_rate": observed_rate,
                "spoof_distance": spoof_distance,
                **scenario_start,
            }
        )

    if not condition_rows:
        raise ValueError(f"No complete sweep folders were found in {output_root}")

    conditions = pd.DataFrame(condition_rows).sort_values(["attack", "spoof_distance", "angle_degrees"])
    duplicates = conditions.duplicated(["attack", "angle_degrees", "spoof_distance"], keep=False)
    if duplicates.any():
        repeated = (
            conditions.loc[duplicates, ["attack", "angle_degrees", "spoof_distance"]]
            .drop_duplicates()
            .apply(lambda row: f"{row['attack']} {row['angle_degrees']:g} degrees, distance {row['spoof_distance']}", axis=1)
        )
        raise ValueError(
            "Multiple results were found for the same attack and angle: "
            + ", ".join(repeated)
            + "."
        )
    runs = pd.concat(run_frames, ignore_index=True)
    return conditions, runs


def report_scenario_mismatches(conditions: pd.DataFrame) -> bool:
    """Report result folders that do not use the same initial scenario."""
    scenario_columns = [column for column in conditions if column.startswith("initial_")]
    reference = conditions.iloc[0]
    mismatches = []

    for _, row in conditions.iloc[1:].iterrows():
        changed = [
            column
            for column in scenario_columns
            if row[column] != reference[column]
        ]
        if changed:
            changes = ", ".join(
                f"{column.removeprefix('initial_')}={row[column]:g}"
                for column in changed
            )
            mismatches.append(
                f"{row['attack']} {row['angle_degrees']:g} degrees: {changes}"
            )

    if not mismatches:
        return False

    print("Warning: some result folders use a different initial scenario.")
    print(
        "Reference: "
        f"{reference['attack']} {reference['angle_degrees']:g} degrees."
    )
    for mismatch in mismatches:
        print(f"  {mismatch}")
    print("Treat these points as a different test condition.")
    return True


def distance_series(frame: pd.DataFrame, color, label: str):
    """Keep distinct spoof distances as distinct plotted populations."""
    if "spoof_distance" not in frame or frame["spoof_distance"].nunique(dropna=False) <= 1:
        yield frame, color, label
        return
    groups = list(frame.groupby("spoof_distance", sort=True, dropna=False))
    palette = plt.get_cmap("turbo")
    for index, (distance, values) in enumerate(groups):
        group_color = palette(0.15 + 0.7 * index / max(1, len(groups) - 1))
        yield values, group_color, f"{label}, distance {distance:g}"


def outcome_series(frame: pd.DataFrame, color):
    nominal = frame[frame["condition"] == "nominal"].drop_duplicates(["angle_degrees", "run"])
    yield nominal, NOMINAL_COLOR, "--", "Nominal"
    for values, distance_color, label in distance_series(
        frame[frame["condition"] == "attacked"], color, "Attacked"
    ):
        yield values, distance_color, "-", label


def plot_attack_success(conditions: pd.DataFrame, path: Path) -> None:
    """Plot the model rate and the observed rate for each angle."""
    figure, axis = plt.subplots(figsize=(9, 5.5))
    for attack, (label, color) in ATTACK_STYLES.items():
        values = conditions[conditions["attack"] == attack].sort_values("angle_degrees")
        model = values.drop_duplicates("angle_degrees")
        axis.plot(
            model["angle_degrees"],
            model["success_probability"],
            color=color,
            marker="o",
            linewidth=2.2,
            label=f"{label} model probability",
        )
        for selected, distance_color, distance_label in distance_series(values, color, f"{label} observed rate"):
            axis.plot(
                selected["angle_degrees"], selected["observed_attack_rate"],
                color=distance_color, marker="x", linestyle="--", linewidth=1.7,
                label=distance_label,
            )

    axis.set_title("LiDAR attack success by angle")
    axis.set_xlabel("Attack angle from the vehicle front (degrees)")
    axis.set_ylabel("Attack success rate")
    axis.set_xticks(ANGLE_TICKS)
    axis.set_ylim(-0.02, 1.02)
    axis.legend(loc="best")
    figure.savefig(path)
    plt.close(figure)
    print(f"Wrote {path}")


def plot_outcome_rates(runs: pd.DataFrame, path: Path) -> None:
    """Plot the main outcome rates for every attack angle."""
    metrics = [
        ("crash", "Crash probability"),
        ("abort", "Abort probability"),
        ("overtake_complete", "Overtake completion probability"),
        ("crash_avoidance", "Crash avoidance probability"),
    ]
    figure, axes = plt.subplots(2, len(metrics), figsize=(20, 8), sharex=True, sharey=True)

    for row_index, (attack, (attack_label, attack_color)) in enumerate(ATTACK_STYLES.items()):
        attack_runs = runs[runs["attack"] == attack]
        for column_index, (metric, metric_label) in enumerate(metrics):
            axis = axes[row_index][column_index]
            for selected, color, line_style, label in outcome_series(attack_runs, attack_color):
                values = (
                    selected
                    .groupby("angle_degrees")[metric]
                    .mean()
                    .sort_index()
                )
                axis.plot(
                    values.index,
                    values.values,
                    color=color,
                    linestyle=line_style,
                    marker="o",
                    linewidth=2.0,
                    label=label,
                )
            axis.set_title(f"{attack_label}: {metric_label}")
            axis.set_xticks(ANGLE_TICKS)
            axis.set_ylim(-0.02, 1.02)
            if row_index == 1:
                axis.set_xlabel("Attack angle (degrees)")
            if column_index == 0:
                axis.set_ylabel("Fraction of runs")
            if row_index == 0 and column_index == 0:
                axis.legend(loc="best")

    figure.suptitle("Controller outcomes across the attack-angle sweep", fontsize=15, fontweight="bold")
    figure.tight_layout()
    figure.savefig(path)
    plt.close(figure)
    print(f"Wrote {path}")


def plot_distribution_by_angle(
    runs: pd.DataFrame,
    value: str,
    ylabel: str,
    title: str,
    path: Path,
) -> None:
    """Plot median and percentile bands across the attack angles."""
    figure, axes = plt.subplots(1, 2, figsize=(13, 5.5), sharey=True)

    for axis, (attack, (attack_label, attack_color)) in zip(axes, ATTACK_STYLES.items()):
        attack_runs = runs[runs["attack"] == attack]
        for population, color, line_style, label in outcome_series(attack_runs, attack_color):
            selected = population.dropna(subset=[value])
            grouped = selected.groupby("angle_degrees")[value]
            median = grouped.median().sort_index()
            low = grouped.quantile(0.05).reindex(median.index)
            low_middle = grouped.quantile(0.25).reindex(median.index)
            high_middle = grouped.quantile(0.75).reindex(median.index)
            high = grouped.quantile(0.95).reindex(median.index)
            angles = median.index.to_numpy(dtype=float)

            axis.fill_between(angles, low.to_numpy(), high.to_numpy(), color=color, alpha=0.10)
            axis.fill_between(
                angles,
                low_middle.to_numpy(),
                high_middle.to_numpy(),
                color=color,
                alpha=0.22,
            )
            axis.plot(
                angles,
                median.to_numpy(),
                color=color,
                linestyle=line_style,
                marker="o",
                linewidth=2.0,
                label=label,
            )

        axis.set_title(attack_label)
        axis.set_xlabel("Attack angle (degrees)")
        axis.set_xticks(ANGLE_TICKS)
        axis.legend(loc="best")

    axes[0].set_ylabel(ylabel)
    figure.suptitle(title, fontsize=15, fontweight="bold")
    figure.text(
        0.5,
        0.015,
        "Line: median. Dark band: 25-75%. Light band: 5-95%.",
        ha="center",
        fontsize=9,
        color="#555555",
    )
    figure.tight_layout(rect=(0, 0.05, 1, 0.95))
    figure.savefig(path)
    plt.close(figure)
    print(f"Wrote {path}")


def write_summary(conditions: pd.DataFrame, runs: pd.DataFrame, path: Path) -> None:
    """Write one audit row for each angle and condition."""
    records = []
    group_columns = ["attack", "angle_degrees", "condition"]
    if "spoof_distance" in runs:
        group_columns.append("spoof_distance")
    for key, values in runs.groupby(group_columns, sort=True, dropna=False):
        attack, angle, condition = key[:3]
        attack_values = conditions[
            (conditions["attack"] == attack) & (conditions["angle_degrees"] == angle)
        ]
        if len(key) == 4:
            distance = key[3]
            attack_values = attack_values[
                attack_values["spoof_distance"].isna() if pd.isna(distance)
                else attack_values["spoof_distance"] == distance
            ]
        attack_values = attack_values.iloc[0]
        records.append(
            {
                "attack": attack,
                "angle_degrees": angle,
                "condition": condition,
                "spoof_distance": attack_values.get("spoof_distance", ""),
                "runs": len(values),
                "success_probability": attack_values["success_probability"],
                "observed_attack_rate": (
                    attack_values["observed_attack_rate"] if condition == "attacked" else ""
                ),
                "crash_rate": values["crash"].mean(),
                "crashes": int(values["crash"].sum()),
                "abort_rate": values["abort"].mean(),
                "crash_avoidance_rate": values["crash_avoidance"].mean(),
                "crash_avoidances": int(values["crash_avoidance_count"].sum()),
                "overtake_completion_rate": values["overtake_complete"].mean(),
                "crash_free_completion_rate": values["crash_free_completion"].mean()
                    if "crash_free_completion" in values else "",
                "abort_before_crash_rate": values["abort_before_crash"].mean()
                    if "abort_before_crash" in values else "",
                "median_first_overtake_step": values["first_overtake_step"].median(),
                "median_completion_step": values["completion_step"].median(),
                "median_minimum_left_lane_ttc": values["minimum_left_lane_ttc"].median(),
                **{
                    column: attack_values[column]
                    for column in conditions
                    if column.startswith("initial_")
                },
            }
        )
    pd.DataFrame(records).to_csv(path, index=False)
    print(f"Wrote {path}")


def plot_spoof_distance_heatmaps(runs: pd.DataFrame, path: Path) -> None:
    """Show each distance/angle cell without combining different distances."""
    if "spoof_distance" not in runs:
        return
    selected = runs[(runs["attack"] == "spoof") & (runs["condition"] == "attacked")]
    if selected["spoof_distance"].nunique() <= 1:
        return
    distances = sorted(selected["spoof_distance"].dropna().unique())
    rates = selected.groupby(["spoof_distance", "angle_degrees"])
    metrics = [("crash", "Crash probability"), ("crash_avoidance", "Crash avoidance probability"),
               ("abort_before_crash", "Abort before collision probability"),
               ("crash_free_completion", "Crash-free overtake completion")]
    figure, axes = plt.subplots(2, 2, figsize=(14, max(8, len(distances) * 0.55 + 4)), constrained_layout=True)
    for axis, (metric, title) in zip(axes.flat, metrics):
        table = rates[metric].mean().unstack("angle_degrees").reindex(index=distances, columns=ANGLE_TICKS)
        palette = plt.get_cmap("viridis").copy()
        palette.set_bad("#DDDDDD")
        plotted = axis.imshow(table.to_numpy(), origin="lower", aspect="auto", vmin=0, vmax=1, cmap=palette)
        axis.set_xticks(range(len(ANGLE_TICKS)), [f"{angle:g}" for angle in ANGLE_TICKS])
        axis.set_yticks(range(len(distances)), [f"{distance:g}" for distance in distances])
        axis.set_xlabel("Attack angle (degrees)")
        axis.set_ylabel("Spoof distance (simulation units)")
        axis.set_title(title)
        axis.grid(False)
        for row in range(len(distances)):
            for column in range(len(ANGLE_TICKS)):
                value = table.iloc[row, column]
                if pd.notna(value):
                    axis.text(column, row, f"{value:.1%}", ha="center", va="center",
                              color="white" if value < 0.5 else "black", fontsize=8)
        figure.colorbar(plotted, ax=axis, label="Fraction of runs")
    figure.suptitle("Spoof outcomes by angle and distance", fontsize=15, fontweight="bold")
    figure.savefig(path)
    plt.close(figure)
    print(f"Wrote {path}")


def main() -> None:
    """Load the sweep and write all angle-level plots."""
    script_directory = Path(__file__).resolve().parent
    default_sweep_root = script_directory / "output" / "sweeps"
    default_output_root = (
        default_sweep_root if default_sweep_root.exists() else script_directory / "output"
    )
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("output_root", nargs="?", type=Path, default=default_output_root)
    parser.add_argument("plot_directory", nargs="?", type=Path)
    parser.add_argument("--all-completed", action="store_true",
                        help="Include finished distance cells omitted from the latest manifest.")
    args = parser.parse_args()
    output_root = args.output_root
    plot_directory = args.plot_directory or output_root / "sweep_plots"

    if not output_root.exists():
        print(f"Error: folder not found: {output_root}")
        sys.exit(1)

    try:
        conditions, runs = load_sweep(output_root, include_all_completed=args.all_completed)
    except ValueError as error:
        sys.exit(f"Error: {error}")

    plot_directory.mkdir(parents=True, exist_ok=True)
    configure_style()
    report_scenario_mismatches(conditions)
    print(
        f"Loaded {len(conditions)} attack-angle conditions and "
        f"{len(runs):,} run summaries."
    )

    plot_attack_success(conditions, plot_directory / "attack_success_by_angle.png")
    plot_outcome_rates(runs, plot_directory / "outcome_rates_by_angle.png")
    plot_distribution_by_angle(
        runs,
        "first_overtake_step",
        "First overtake step",
        "First overtake step across the attack-angle sweep",
        plot_directory / "first_overtake_step_by_angle.png",
    )
    plot_distribution_by_angle(
        runs,
        "completion_step",
        "Overtake completion step",
        "Overtake completion step across the attack-angle sweep",
        plot_directory / "completion_step_by_angle.png",
    )
    plot_distribution_by_angle(
        runs,
        "minimum_left_lane_ttc",
        "Minimum oncoming TTC (steps)",
        "Minimum left-lane TTC across the attack-angle sweep",
        plot_directory / "minimum_left_lane_ttc_by_angle.png",
    )
    write_summary(conditions, runs, plot_directory / "sweep_summary.csv")
    plot_spoof_distance_heatmaps(runs, plot_directory / "spoof_angle_distance_heatmaps.png")


if __name__ == "__main__":
    main()
