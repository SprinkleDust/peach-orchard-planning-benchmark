# Peach orchard robot positioning and navigation: experimental companion

This repository accompanies the manuscript *Research on Positioning and Navigation Algorithm of Peach Orchard Bagging Robot*. It provides the data and evaluation scripts for the supplementary RGB-D comparison (Section 4.1.2, Fig. 18 and Table 2) and the recorded corridor-planning experiments (Section 4.2.3, Tables 6–10).

## Supplementary RGB-D comparison

The three synchronized TUM trajectories in `results/rgbd/` contain the same 129 timestamps over 51.20 seconds. From the repository root, with evo, NumPy and Matplotlib installed:

```sh
bash experiments/rgbd/evaluate.sh
```

The command recomputes the translational APE archives and the three-trajectory overlay in `output/rgbd/`. Each estimate is independently aligned to the camera-only RGB-D reference using a rigid transformation without scale correction. The TUM and evo files use meters. The manuscript figure and Table 2 use millimeters.

The supplementary scripts can also extract RGB-D and FAST-LIO trajectories from an authorized copy of the raw recording or replay its LiDAR and IMU topics through a separately installed LeGO-LOAM workspace. Run `python3 experiments/rgbd/from_bag.py --help` in a ROS Noetic environment, or `bash experiments/rgbd/replay_lego.sh` for the relevant arguments. The repository includes the left-camera static transforms required by the visual script.

## Corridor planning results

`Map/` contains the three 0.10 m resolution corridor maps. `results/` contains 1,890 archived planner attempts. Table 6 task coordinates are recorded in the start and goal columns. The original-configuration, common-rule, and safety-window trials support Tables 7–9, and the matched-task summary supports Table 10.

```sh
python3 experiments/rrt_corridors/summarize.py results/trials.csv
python3 experiments/rrt_corridors/summarize.py results/common_trials.csv
python3 experiments/rrt_corridors/summarize.py results/window_trials.csv
python3 experiments/rrt_corridors/matched.py results/common_trials.csv
```

The first three commands reconstruct the aggregate and task-level statistics with failures included in success rates. The last command reconstructs the matched-task metrics. Runtime values are those logged during the original benchmark.

## Availability

This release supports recomputing metrics and tables from the supplied intermediate data. It includes neither the original raw sensor recording nor the planner implementations. Redistribution rights for parts of the planner implementation could not be verified. The complete robot mapping and control stack and the older orchard experiments are outside the scope of this release.
