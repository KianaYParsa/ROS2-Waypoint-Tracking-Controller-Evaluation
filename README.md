<div align="center">

# 🧭 ROS 2 Waypoint Controller Lab

### Comparative Evaluation of Waypoint-Tracking Controllers in Gazebo

<p>
  <strong>Follow-the-Carrot</strong> &nbsp;•&nbsp;
  <strong>Pure Pursuit</strong> &nbsp;•&nbsp;
  <strong>Stanley</strong>
</p>

<p>
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS_2-Humble-22314E?style=for-the-badge&logo=ros&logoColor=white">
  <img alt="Gazebo Fortress" src="https://img.shields.io/badge/Gazebo-Fortress-F58113?style=for-the-badge&logo=gazebo&logoColor=white">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-Controller_Nodes-00599C?style=for-the-badge&logo=cplusplus&logoColor=white">
  <img alt="Jupyter" src="https://img.shields.io/badge/Jupyter-Analysis-F37626?style=for-the-badge&logo=jupyter&logoColor=white">
</p>

<p>
  <img alt="Experiments" src="https://img.shields.io/badge/Experiments-90_complete_runs-2EA44F?style=flat-square">
  <img alt="Controllers" src="https://img.shields.io/badge/Controllers-3-7B61FF?style=flat-square">
  <img alt="Routes" src="https://img.shields.io/badge/Route_difficulties-3-E91E63?style=flat-square">
  <img alt="Dataset" src="https://img.shields.io/badge/Dataset-Included-00A6A6?style=flat-square">
</p>

An end-to-end ROS 2 experimental workspace for studying how three waypoint-tracking
controllers respond as route geometry becomes increasingly demanding.

[**Quick Start**](#-quick-start) ·
[**Results**](#-visual-results) ·
[**Notebook**](#-interactive-notebook) ·
[**Dataset**](results/)

<br>

<img src="results/figures/custom_routes_preview.png" alt="Easy, medium, and hard routes" width="880">

<sub>The easy, medium, and hard reference routes used in the evaluation.</sub>

</div>

---

## ✨ At a glance

| **90** completed trials | **3** controllers | **3** route difficulties | **5** evaluation metrics |
|:---:|:---:|:---:|:---:|
| Reproducible dataset | Same simulation platform | Easy → Medium → Hard | Accuracy, time and effort |

This repository combines the simulation environment, controller implementations,
automated experiment runners, a validated dataset, generated figures, and an
interactive Jupyter notebook in one reproducible project.

## 🎯 Project overview

Waypoint tracking is a core task in autonomous mobile robotics. Different lateral
controllers can follow the same path while producing very different tracking errors,
completion times, and steering behavior. This project compares three established
approaches under controlled and repeatable simulation conditions.

| Controller | General approach | Role in this project |
|---|---|---|
| **Follow-the-Carrot** | Steers toward a target point ahead of the vehicle | Simple geometric baseline |
| **Pure Pursuit** | Uses a look-ahead point and vehicle geometry | Geometry-based tracking controller |
| **Stanley** | Combines heading and cross-track errors | Error-feedback tracking controller |

Each controller is evaluated on three custom waypoint routes:

| Route | Difficulty | Purpose |
|---|:---:|---|
| Easy | Low | Smooth baseline route with limited steering demand |
| Medium | Moderate | More variation in curvature and direction |
| Hard | High | Most demanding route for tracking and steering |

```text
3 controllers × 3 routes × 10 runs = 90 complete experiments
```

## 🚀 Main features

- ROS 2 Humble packages written in C++ and built with `ament_cmake`
- Gazebo Fortress simulation of an Ackermann-steered vehicle
- ROS-Gazebo bridge for pose, odometry, and velocity commands
- Automated repeated-run collection with timeout and cleanup handling
- CSV recording of trajectories and controller metrics
- Protected final dataset separated from exploratory test output
- Interactive experiment and analysis notebook
- Statistical summaries and publication-ready figures
- Portable scripts with no hard-coded username or workspace directory

## 📐 Evaluation metrics

| Metric | Description |
|---|---|
| Average lateral distance | Mean distance between the trajectory and reference route |
| Maximum lateral distance | Largest observed deviation from the route |
| Completion time | Time required to complete the route |
| Mean speed | Average vehicle speed during a completed run |
| Mean absolute steering | Average magnitude of the steering command |

Lower lateral-distance values represent more accurate tracking. Completion time and
steering effort should be interpreted together with accuracy.

## 📊 Dataset summary

All nine controller-route combinations reached the target of ten complete runs.
The validation record is available in
[`results/final_10runs_report.txt`](results/final_10runs_report.txt), while aggregated
statistics are stored in
[`results/controller_comparison_grouped_stats.csv`](results/controller_comparison_grouped_stats.csv).

| Controller | Route | Mean lateral distance | Mean max. distance | Mean time (s) |
|---|---|---:|---:|---:|
| Follow-the-Carrot | Easy | 0.01959 | 0.06876 | 121.26 |
| Follow-the-Carrot | Medium | 0.02774 | 0.11064 | 144.53 |
| Follow-the-Carrot | Hard | 0.03090 | 0.13897 | 172.54 |
| Pure Pursuit | Easy | 0.00997 | 0.04839 | 121.98 |
| Pure Pursuit | Medium | 0.02364 | 0.13988 | 145.63 |
| Pure Pursuit | Hard | 0.03412 | 0.13685 | 164.82 |
| Stanley | Easy | 0.11727 | 0.38375 | 115.36 |
| Stanley | Medium | 0.15718 | 0.54242 | 139.17 |
| Stanley | Hard | 0.17258 | 0.64758 | 160.19 |

> These values describe this simulation, vehicle configuration, route set, and
> controller tuning. They are not universal rankings of the algorithms.

## 🖼️ Visual results

<table>
  <tr>
    <td align="center" width="50%">
      <img src="results/figures/mean_avg_lateral_distance.png" alt="Mean lateral distance" width="100%"><br>
      <strong>Mean lateral tracking error</strong>
    </td>
    <td align="center" width="50%">
      <img src="results/figures/mean_completion_time.png" alt="Mean completion time" width="100%"><br>
      <strong>Mean route completion time</strong>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="results/figures/trajectory_overlay_easy.png" alt="Easy trajectory overlay" width="100%"><br>
      <strong>Easy-route trajectory overlay</strong>
    </td>
    <td align="center" width="50%">
      <img src="results/figures/trajectory_overlay_hard.png" alt="Hard trajectory overlay" width="100%"><br>
      <strong>Hard-route trajectory overlay</strong>
    </td>
  </tr>
</table>

<div align="center">

**See the complete gallery in [`results/figures/`](results/figures/).**

</div>

## 🗂️ Repository structure

```text
.
├── src/
│   ├── wayp_plan_tools/              # Controller and waypoint nodes
│   └── sim_wayp_plan_tools/          # Gazebo integration and CSV tools
├── results/
│   ├── follow_the_carrot/            # Per-route experiment CSV files
│   ├── pure_pursuit/
│   ├── stanley/
│   └── figures/                      # Charts and trajectory plots
├── run_controller_route_with_csv.sh  # Generic experiment runner
├── run_complete_to_10.sh             # Repeated-run collector
├── run_gazebo.sh                     # Headless simulation
├── run_gazebo_gui.sh                 # Graphical simulation
├── plot_custom_tracks.py             # Route preview utility
├── requirements.txt                  # Python dependencies
└── Waypoint_Controller_Comparison_Interactive_Notebook.ipynb
```

Generated `build/`, `install/`, and `log/` directories are excluded and must be
recreated locally.

## 🧰 Requirements

- Ubuntu 22.04 LTS
- ROS 2 Humble
- Gazebo Fortress (`ign gazebo`)
- `ros-humble-ros-gz-bridge`
- `colcon`
- Python 3

> The simulation targets Ubuntu/Linux. The repository can be viewed on any system,
> but ROS 2 and Gazebo should run in a compatible Linux environment.

## ⚙️ Installation

### 1. Install dependencies

Install ROS 2 Humble and Gazebo Fortress using their official instructions, then:

```bash
sudo apt update
sudo apt install \
  ros-humble-ros-gz-bridge \
  python3-colcon-common-extensions \
  python3-venv
```

### 2. Clone and build

```bash
git clone https://github.com/KianaYParsa/ROS2-Waypoint-Tracking-Controller-Evaluation.git
cd ROS2-Waypoint-Tracking-Controller-Evaluation

source /opt/ros/humble/setup.bash
colcon build \
  --packages-select wayp_plan_tools sim_wayp_plan_tools \
  --symlink-install
source install/local_setup.bash
```

### 3. Install notebook dependencies

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```

### 4. Enable runner scripts

```bash
chmod +x ./*.sh
```

## 🏁 Quick start

Build the workspace, then open two terminals at the repository root.

**Terminal 1 — start Gazebo:**

```bash
./run_gazebo_gui.sh
```

For headless execution, use `./run_gazebo.sh` instead.

**Terminal 2 — run a controller-route pair:**

```bash
./run_pure_pursuit_easy_with_csv.sh
```

Other examples:

```bash
./run_follow_the_carrot_medium_with_csv.sh
./run_pure_pursuit_hard_with_csv.sh
./run_stanley_easy_with_csv.sh
```

Or use the generic runner:

```bash
./run_controller_route_with_csv.sh pure_pursuit easy
./run_controller_route_with_csv.sh stanley hard
```

## 🧪 Experiment workflow

- Manual runs write to `test_runs/csv/<controller>/<route>/`.
- Runtime logs are written below `log/` or `test_logs/` and ignored by Git.
- The validated reference dataset remains under `results/`.
- Manual scripts refuse to overwrite the protected final dataset.

Run a short preliminary collection:

```bash
./run_preliminary_3runs.sh
```

Collect up to ten complete runs for every pair:

```bash
./run_complete_to_10.sh
```

> Back up `results/` before deliberately collecting a new final dataset.

## 📓 Interactive notebook

The notebook provides controller and route selectors, optional experiment execution,
CSV validation, statistical summaries, and visualization tools.

Start Jupyter from the repository root:

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
source .venv/bin/activate
jupyter notebook Waypoint_Controller_Comparison_Interactive_Notebook.ipynb
```

Opening the notebook does **not** start Gazebo automatically. Saved results can be
analyzed without running the simulator.

## 📦 Important result files

| File | Purpose |
|---|---|
| `controller_comparison_summary.csv` | One summarized record per run |
| `controller_comparison_validation.csv` | Dataset completeness checks |
| `controller_comparison_grouped_stats.csv` | Statistics by controller and route |
| `controller_comparison_statistics.csv` | Pairwise statistical comparisons |
| `final_10runs_report.txt` | Final collection report |
| `figures/` | Boxplots, route previews, and trajectory overlays |

## 🤖 ROS 2 packages

### `wayp_plan_tools`

Provides waypoint loading and saving, target-point selection, controller nodes,
obstacle-avoidance utilities, and metric output. Important executables include
`follow_the_carrot`, `single_goal_pursuit`, `stanley_control`, `waypoint_loader`,
`waypoint_to_target`, and `echo_metrics`.

### `sim_wayp_plan_tools`

Provides Gazebo integration, visualization, TF publication, and CSV collection.
Important executables include `pose_arr_to_tf`, `vehicle_marker_node`, `visuals`,
and `csv_saver`.

## 🩺 Troubleshooting

**ROS package not found**

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

**Shell script returns `Permission denied`**

```bash
chmod +x ./*.sh
```

**Gazebo GUI does not open**

Verify that `DISPLAY` or `WAYLAND_DISPLAY` is available, or use `./run_gazebo.sh`.

**Notebook cannot find the workspace**

Stop Jupyter and launch it again from the repository root.

## 🔁 Reproducibility notes

- The committed `results/` directory is the reference dataset.
- Every controller-route pair contains ten complete runs.
- Route definitions are in `src/sim_wayp_plan_tools/csv/custom_*_track.csv`.
- Timing can vary with CPU, graphics, and simulator performance.
- Retuning controller parameters can change comparative results.

## ⚖️ Upstream projects and licensing

The ROS packages under `src/` are derived from these JKK Research projects:

- [jkk-research/wayp_plan_tools](https://github.com/jkk-research/wayp_plan_tools)
- [jkk-research/sim_wayp_plan_tools](https://github.com/jkk-research/sim_wayp_plan_tools)

Their original documentation, attribution, and package license files were retained.
Review these files before redistribution:

- `src/wayp_plan_tools/LICENSE`
- `src/sim_wayp_plan_tools/LICENSE`

Do not remove existing copyright or attribution notices.

## 📝 Citation

```bibtex
@software{waypoint_controller_comparison_2026,
  title  = {ROS 2 Waypoint Controller Evaluation},
  author = {Kiana Y. Parsa},
  year   = {2026},
  url    = {https://github.com/KianaYParsa/ROS2-Waypoint-Tracking-Controller-Evaluation}
}
```

## 🙌 Acknowledgements

This project builds on the open-source waypoint planning and simulation packages
published by JKK Research and uses the ROS 2 and Gazebo ecosystems.

---

<div align="center">

Built with **ROS 2**, **Gazebo**, **C++**, and a healthy respect for reproducible experiments. 🤖

<sub>If this project helps your work, consider giving the repository a ⭐.</sub>

</div>
