# CapSel crash avoidance

The road has three lane centres: the ego/lead lane at `y=2`, the oncoming lane at `y=6`, and an empty emergency lane at `y=10`, farther left. Normal overtaking still uses the two traffic lanes.

The abort threshold is calculated every tick from the ego speed, signed lead gap and speed, oncoming speed, braking time, RSS return clearance, and lane-change time. It reserves enough distance to abort now or after one more tick of the current action, using the weakest normal braking (three speed units per tick) and the largest acceleration allowed by that action. Safety monitoring can interrupt a timed overtake action. Once an abort begins, it stays committed until the ego returns right, even if a spoofed detection disappears. The ego brakes until it has an RSS gap ahead of or behind the lead car before returning.

Before starting a pass, the controller uses the slowest permitted acceleration to bound completion time, then the fastest permitted travel over that time to bound the distance closed by oncoming traffic. During the pass, it checks the remaining completion distance as well as the abort distance. It initiates an abort when another tick would exhaust the calculated return clearance and a safe pass completion is no longer available. There is no fixed 220-unit abort threshold or fixed 220-unit planning buffer. `required_abort_distance` and `required_pass_distance` record the current calculated clearances in preview and saved-run CSVs, and replays display them.

If the weakest normal braking would make an abort unsafe, the abort uses maximum braking (five speed units per tick). Return-right motion in abort mode holds its longitudinal speed. If the abort is already unsafe even with maximum braking, the controller enters `CRASH AVOIDANCE`. Its collision projection checks overlap throughout each tick, including the return into the lead car's lane. While already aborting, it repeats this check every tick, including during a timed action. This prediction uses perceived oncoming traffic, including spoofed vehicles; a vehicle hidden by a removal attack cannot trigger it until detected.

Crash avoidance overrides the timed action and the ordinary return-right rules. The ego moves farther left by two lateral units per tick, brakes at five speed units per tick, and remains stopped in the emergency lane for the rest of the run. A full lane change from `y=6` to `y=10` takes two ticks. Physical collision checks remain active throughout the maneuver; a threat detected too late can still cause a crash. Emergency use is recorded as a keep-right violation in the safety metrics.

Preview and saved-run CSVs include `controller_mode=6`, `controller_mode_name=CRASH AVOIDANCE`, `crash_avoidance`, and `crash_avoidance_count`. Emergency maneuvers also count as aborts. Both replay tools show the emergency lane above the oncoming lane, and the plots report emergency use separately from crashes and ordinary overtake completion.

`crash_avoidance_count.txt` records the attacked-run total alongside `crash_count.txt`, each as `count/runs`. Console output reports both nominal and attacked totals. A crash avoidance counts once when initiated before any collision. Starts after the first collision are excluded; an attempt begun before a collision still counts if the car subsequently crashes, including later within that same tick. The cumulative `crash_avoidance` flag and count retain valid earlier attempts. Plotting applies the same rule, including to older exports that only record controller modes. Sweep summaries include both `crashes` and `crash_avoidances` as well as their rates.

## Sweeping spoof angle and distance

From the CapSel folder, supply a comma-separated distance list:

```powershell
..\..\gradlew.bat :examples:CapSel:run --args="spoof sweep --spoof-distances 50,100,150,200,219,220,250 --seed 4172297109663331294"
```

Every distance runs the nine angles from 0 to 20 degrees in 2.5-degree increments, with 1,000 saved runs per condition. Add `--quick` for three saved runs and reduced property sampling per combination. One base seed is used for the entire grid, including when `--random-seed` is selected, so the nominal runs match across distances and angles. To compare against a removal sweep, use its explicit seed and the same run settings.

Results are saved under `output/sweeps/spoof_seed_<seed>_distance_sweep/distance_<value>/spoof_<angle>deg/`. A manifest lists the requested combinations. Each combination has its own replay, saved trajectories, crash total, crash-avoidance total, and property results. `--spoof-distance` remains available for a single distance; `--spoof-distances` requires a spoof sweep and cannot be combined with it.

The default spoof distance is 219 units, independently configured from the controller's abort calculation. The configured distance is refreshed relative to the ego while the attack is active. There is no universal spoof-distance cutoff: a spoof farther than 220 may require an abort, and a nearer one may still leave enough clearance, depending on the current speeds and lead gap. Attack success probabilities still come from the bearing tables; this sweep changes the perceived geometry rather than inventing a distance-dependent success curve.

Generate the combined removal/spoof plots with:

```powershell
python plot_sweep_distributions.py
```

The plotter selects the latest complete sweep for each attack, keeps different spoof distances as separate curves, and adds `spoof_angle_distance_heatmaps.png`. The heatmaps show crashes, crash avoidances, aborts initiated before a collision, and crash-free overtake completion. `sweep_summary.csv` includes distance as a separate column. To plot only one grid, pass its folder explicitly.

To reproduce the four analysis heatmaps (emergency use, crash-free completion, unfinished runs without emergency use, and added completion time), run:

```powershell
python plot_spoof_heatmaps.py "output\sweeps\spoof_seed_4172297109663331294_distance_sweep"
```

This writes `heatmaps/spoof_distance_angle_observations.png` and `heatmaps/spoof_heatmap_summary.csv` inside that grid folder. It includes every finished cell, including earlier distances omitted from the latest manifest. Missing cells are grey. Percentages use the actual number of saved runs per cell. Added completion time compares the same run ID with its nominal counterpart, including only runs that complete without a crash in both conditions. All nominal CSVs must still match. The general plotter also accepts `--all-completed` to include earlier distances.

## Replaying saved events

Both replay tools select the entire first saved run containing the requested event, starting at its first tick:

```powershell
python animate_simulation.py "output\sweeps\spoof_seed_4172297109663331294_distance_sweep\distance_150.0\spoof_7_5deg\runs_attacked.csv" --first-avoidance
python animate_simulation.py "output\sweeps\removal_seed_4172297109663331294\removal_0deg\runs_attacked.csv" --first-crash
```

Change the distance and angle folders as needed; `spoof_7_5deg` means 7.5 degrees. `--first-avoidance` excludes emergency starts after a previous collision and reports when no matching run exists. `--first-crash` reports when the batch has no crashes. Use `--run ID` to replay a particular saved run instead. To save a video, replace `animate_simulation.py` with `render_mp4.py` and insert an output filename such as `replay.mp4` before the selection flag.
