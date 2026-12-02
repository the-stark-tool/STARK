"""Plot spoof emergency use, completion, unfinished runs, and added completion time.

Usage:
    python plot_spoof_heatmaps.py distance_sweep_folder [plot_directory]

Includes every finished cell in the grid, even if an earlier distance was omitted
from the latest manifest. Missing cells remain grey. Nominal trajectories must
match across cells; completion delays compare the same saved run ID.
"""

import argparse
from pathlib import Path

import pandas as pd

from plot_sweep_distributions import ANGLE_TICKS, configure_style, load_sweep, plt


def summarize_heatmaps(runs: pd.DataFrame) -> pd.DataFrame:
    """Return counts, percentages, and paired completion delays for every cell."""
    spoof = runs[runs["attack"] == "spoof"]
    attacked = spoof[spoof["condition"] == "attacked"].copy()
    attacked = attacked[attacked["spoof_distance"].notna()]
    if attacked.empty:
        raise ValueError("No spoof distance-sweep results were found.")

    nominal = spoof[spoof["condition"] == "nominal"].drop_duplicates("run").set_index("run")
    nominal_completion = nominal.loc[nominal["crash_free_completion"] > 0.5, "completion_step"]
    completed = attacked["crash_free_completion"] > 0.5
    attacked["completion_delay"] = (
        attacked["completion_step"] - attacked["run"].map(nominal_completion)
    ).where(completed)
    attacked["unfinished_without_avoidance"] = (
        (attacked["crash"] < 0.5) & ~completed & (attacked["crash_avoidance"] < 0.5)
    ).astype(float)
    summary = attacked.groupby(["spoof_distance", "angle_degrees"]).agg(
        runs=("run", "size"),
        crashes=("crash", "sum"),
        crash_avoidances=("crash_avoidance", "sum"),
        completed=("crash_free_completion", "sum"),
        unfinished=("unfinished_without_avoidance", "sum"),
        paired_completions=("completion_delay", "count"),
        mean_paired_completion_delay=("completion_delay", "mean"),
    )
    for metric in ("crashes", "crash_avoidances", "completed", "unfinished"):
        summary[f"{metric}_percent"] = 100.0 * summary[metric] / summary["runs"]
    return summary.reset_index()


def plot_heatmaps(summary: pd.DataFrame, path: Path) -> None:
    """Save the four analysis panels with percentages based on actual run counts."""
    distances = sorted(summary["spoof_distance"].unique())
    metrics = [
        ("crash_avoidances_percent", "Emergency maneuver initiated (%)", True),
        ("completed_percent", "Overtake completed within the run (%)", True),
        ("unfinished_percent", "Unfinished without emergency mode (%)", True),
        ("mean_paired_completion_delay", "Mean added time among completed overtakes (ticks)", False),
    ]
    configure_style()
    figure, axes = plt.subplots(
        2, 2, figsize=(16, max(9, len(distances) * 0.55 + 6)), constrained_layout=True,
    )
    for axis, (metric, title, percentage) in zip(axes.flat, metrics):
        table = summary.pivot(index="spoof_distance", columns="angle_degrees", values=metric)
        table = table.reindex(index=distances, columns=ANGLE_TICKS)
        finite = table.stack().dropna()
        minimum = 0 if percentage or finite.empty else min(0, float(finite.min()))
        maximum = 100 if percentage else max(1, float(finite.max()) if not finite.empty else 1)
        palette = plt.get_cmap("viridis" if percentage else "magma").copy()
        palette.set_bad("#DDDDDD")
        plotted = axis.imshow(table.to_numpy(), origin="lower", aspect="auto", cmap=palette,
                              vmin=minimum, vmax=maximum)
        axis.set_xticks(range(len(ANGLE_TICKS)), [f"{angle:g}" for angle in ANGLE_TICKS])
        axis.set_yticks(range(len(distances)), [f"{distance:g}" for distance in distances])
        axis.set_xlabel("Attack angle (degrees)")
        axis.set_ylabel("Spoof distance (simulation units)")
        axis.set_title(title)
        axis.grid(False)
        for row in range(len(distances)):
            for column in range(len(ANGLE_TICKS)):
                value = table.iloc[row, column]
                label = f"{value:.1f}" if pd.notna(value) else "n/a"
                color = "black"
                if pd.notna(value):
                    red, green, blue, _ = palette(plotted.norm(value))
                    if 0.2126 * red + 0.7152 * green + 0.0722 * blue < 0.5:
                        color = "white"
                axis.text(column, row, label, ha="center", va="center", fontsize=8, color=color)
        figure.colorbar(plotted, ax=axis, label="Percent of runs" if percentage else "Ticks")
    figure.suptitle("Spoof effects across distance and angle", fontsize=18, fontweight="bold")
    counts = summary["runs"].unique()
    count_label = f"{int(counts[0]):,} saved runs per cell. " if len(counts) == 1 else ""
    figure.supxlabel(
        count_label + "Added time compares completed runs with the matching nominal run.", fontsize=10,
    )
    figure.savefig(path)
    plt.close(figure)
    print(f"Wrote {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("distance_sweep_folder", type=Path)
    parser.add_argument("plot_directory", nargs="?", type=Path)
    args = parser.parse_args()
    root = args.distance_sweep_folder
    if not root.is_dir():
        parser.error(f"Folder not found: {root}")
    output = args.plot_directory or root / "heatmaps"
    try:
        _, runs = load_sweep(root, include_all_completed=True)
        summary = summarize_heatmaps(runs)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    output.mkdir(parents=True, exist_ok=True)
    summary_path = output / "spoof_heatmap_summary.csv"
    summary.to_csv(summary_path, index=False)
    print(f"Loaded {len(summary)} distance/angle cells. Wrote {summary_path}")
    plot_heatmaps(summary, output / "spoof_distance_angle_observations.png")


if __name__ == "__main__":
    main()
