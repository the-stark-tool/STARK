"""Shared event counting for CapSel saved runs."""

import pandas as pd


def counted_crash_avoidances(frame: pd.DataFrame) -> pd.Series:
    """Return cumulative maneuver counts, excluding starts after a prior crash.

    Use the logged counter when present, with controller transitions as a fallback
    for older exports. A maneuver may begin before a collision within the same
    tick: controller updates precede motion. Such an attempt remains counted.
    """
    group_columns = [column for column in ("condition", "run") if column in frame]
    ordered = frame.sort_values([*group_columns, "step"], kind="stable")
    keys = [ordered[column] for column in group_columns]
    prior_crash = ordered["crash"].groupby(keys, sort=False).transform(
        lambda values: values.cummax().shift(fill_value=0.0)
    )
    active = (ordered["controller_mode"] == 6.0).astype(float)
    starts = active.groupby(keys, sort=False).diff().fillna(active).clip(lower=0.0)
    if "crash_avoidance_count" in ordered:
        recorded = ordered["crash_avoidance_count"]
        increments = recorded.groupby(keys, sort=False).diff().fillna(recorded).clip(lower=0.0)
        starts = increments.where(recorded.notna(), starts)
    valid_starts = starts.where(prior_crash < 0.5, 0.0)
    return valid_starts.groupby(keys, sort=False).cumsum().reindex(frame.index)
