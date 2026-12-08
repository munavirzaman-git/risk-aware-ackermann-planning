# Reproducing the results

Everything here runs from the workspace root (`~/autonomous_vehicle_ws`, the repository root) after the
build in step 1. The raw results of every logged run are committed under `docs/results/`, with the method
and the numbers in `docs/validation_log.md`; this guide says how to produce each of them again.

All results were produced on one machine ("cclab": Ubuntu 24.04, ROS 2 Jazzy, Gazebo Sim 8, 64 cores).
Run times below are the measured ones there; *not timed* means no run time was recorded.

## 0. Requirements

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), `ros_gz`, `ackermann_msgs`
  (`rosdep install` in step 1 installs the ROS dependencies).
- CasADi 3.8.2 with IPOPT, built into `~/opt/casadi` (README, "Building CasADi"). Needed by
  `av_trajectory_optimization` (Phase 6) and the MPC (`av_control`, Phase 8). The validation scripts find
  CasADi's IPOPT plugin and METIS under `~/opt` themselves and set `LD_LIBRARY_PATH`.
- Python 3 with `numpy`, `matplotlib`, `pyyaml` (analysis scripts and figures).
- Optional: the Prius visual mesh (`src/av_description/meshes/README.md`). It is not in the repository
  (generated locally; the Fuel model is CC0 1.0); without it the vehicle renders as boxes and cylinders. Collision geometry and
  every result are identical either way.

## 1. Build and unit tests

```bash
cd ~/autonomous_vehicle_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test && colcon test-result --verbose | tail -3
source install/setup.bash
```

Expected: 15 packages built; all tests pass, 0 failures (gtest suites in `av_core`, `av_global_planning`,
`av_local_planning`, `av_prediction`, `av_risk`, `av_trajectory_optimization`, `av_control`,
`av_vehicle_interface`, `av_safety`).

## 2. Library benchmarks (no Gazebo)

Seeded and deterministic: the same command gives the same CSV. Each tool prints its usage with `--help`
(any unknown argument). Write outputs outside `docs/results/` and compare with the committed file.

| Phase | Command | Committed result | Log section |
|---|---|---|---|
| 3 | `ros2 run av_global_planning hybrid_astar_benchmark --seeds 50 --csv /tmp/p3.csv` | `phase3_m2_hybrid*.csv`, `phase3_m3_hybrid*.csv` | Phase 3 M2, M3 |
| 4 | `ros2 run av_local_planning frenet_benchmark --seeds 50 --csv /tmp/p4.csv` | `phase4_m2*.csv` | Phase 4 M2 |
| 4 | `ros2 run av_local_planning frenet_closed_loop --csv /tmp/p4cl.csv` | `phase4_m3_closed*.csv` | Phase 4 M3 |
| 5 | `ros2 run av_prediction prediction_eval --csv /tmp/p5pred.csv` | `phase5_m1*.csv` | Phase 5 M1 |
| 5 | `ros2 run av_local_planning traffic_benchmark --csv /tmp/p5.csv` | `phase5_m2*.csv` | Phase 5 M2 |
| 6 | `ros2 run av_trajectory_optimization refine_compare --out /tmp/p6cpp.csv` | `phase6_m2_cpp_vs*.csv` | Phase 6 M2 |
| 6 | `ros2 run av_trajectory_optimization refine_closed_loop --csv /tmp/p6cl.csv` | `phase6_m3_closed*.csv` | Phase 6 M3 |
| 7 | `ros2 run av_risk risk_eval --csv /tmp/p7risk.csv` | `phase7_m1_risk*.csv`, `phase7_m3a_risk_eval.csv` | Phase 7 M1, M3a |
| 7 | `ros2 run av_local_planning policy_benchmark --csv /tmp/p7pol.csv` | `phase7_m2*.csv`, `phase7_m3a_policies.csv` | Phase 7 M2, M3a |
| **7** | `ros2 run av_local_planning risk_experiment --csv /tmp/p7exp.csv` (defaults = the experiment: 30 seeds, noise 0.15/0.30/0.50, friction 1.0/0.5) | **`phase7_m3b_experiment.csv`** (2,160 drives) | Phase 7 M3b |
| **8** | `ros2 run av_control tracking_benchmark --seeds 30 --mpc-v1 --csv /tmp/p8.csv` (`--mpc-v1`: the M2 run used the first MPC; the default is v2 since M3b) | **`phase8_m2_tracking.csv`** | Phase 8 M2 |
| 8 | `OUT=/tmp/p8m3 bash src/av_control/scripts/run_phase8_m3.sh` (model-mismatch sweep; `SET=m3b` for MPC v2) | `phase8_m3*.csv`, `phase8_m3b*.csv` | Phase 8 M3, M3b |
| **9** | `ros2 run av_control safety_replay --csv /tmp/p9.csv --faults-csv /tmp/p9f.csv` (about 1 min on 32 threads) | **`phase9_m2_plans.csv`**, **`phase9_m2_faults.csv`** | Phase 9 M2 |

Rows in **bold** are the ones checked on a clean checkout in Phase 10 M3 (section 6). The others are the
tools that produced the committed files; arguments not shown are the tools' defaults, and the exact
invocation of each logged run is described in its log section.

Statistics behind the tables: `src/av_control/scripts/analyze_tracking.py` (Phase 8, paired Wilcoxon with
Holm correction; also used for Phase 7), `analyze_m3.py`, `analyze_m3b.py`.

## 3. Gazebo validations

Each script runs its scenarios one after the other, headless (`GUI=true` shows Gazebo and RViz), and
writes its CSVs under
`docs/results/` (overwriting the committed ones: commit or stash first, or set `TAG`).

| Phase | Command | Output | Run time |
|---|---|---|---|
| 4 | `bash src/av_simulation/scripts/run_phase4_validation.sh` | `phase4_m4_gazebo.csv` | not timed |
| 5 | `bash src/av_simulation/scripts/run_phase5_validation.sh` | `phase5_m3_gazebo.csv` | not timed |
| 6 | `bash src/av_simulation/scripts/run_phase6_validation.sh` | `phase6_m4_gazebo*.csv` | not timed |
| 7 | `bash src/av_simulation/scripts/run_phase7_validation.sh` | `phase7_m4_gazebo_{nominal,risk_aware}.csv` | not timed |
| 8 | `bash src/av_simulation/scripts/run_phase8_validation.sh` (15 drives: 3 controllers x 5 scenarios; `POSE_AGE_COMP=true` for the M4e record run) | `phase8_m4_gazebo*.csv` | not timed |
| 9 | `bash src/av_simulation/scripts/run_phase9_validation.sh` (validator on, 5 drives) | `phase9_m3_gazebo.csv`, `phase9_m3_safety.csv` | ~10 min |
| 9 | `bash src/av_simulation/scripts/run_phase9_faults.sh` (fault campaign, 8 drives) | `phase9_m4_faults.csv`, `phase9_m4_gazebo.csv` | ~15 min |

Gazebo runs are single runs per scenario: they show the integrated system working, and small differences
from the committed numbers between runs are expected (physics timing). The statistical claims come from
section 2. Expected outcomes: 0 collisions in every drive; Phase 9 clean runs 0 vetoes during the run;
fault campaign every fault vetoed by its check (F2 without the controller watchdog does not stop, by
design of that test; `run_phase9_faults.sh` runs it both ways).

Single drive, for a look:

```bash
ros2 launch av_simulation sim.launch.py \
  road_scenario:=$(ros2 pkg prefix av_simulation)/share/av_simulation/traffic_scenarios/hard_brake_1.yaml \
  margin_policy:=risk_aware dynamic_geometry:=boxes emergency_stop:=true ca_when_braking:=true \
  controller:=mpc safety:=true
```

Add `fault:=F1` (F1-F7, see `docs/phase9_safety_design.md`) and `fault_after:=15` to inject a fault.

## 4. Figures and key-results table

```bash
python3 tools/make_figures.py
```

Reads only `docs/results/*.csv`; writes `docs/figures/*.png` and `docs/results/key_results.md`.

## 5. Known pitfalls

- `libmetis.so: cannot open shared object file` when running the MPC by hand: add CasADi's and METIS's
  `lib` folders under `~/opt` to `LD_LIBRARY_PATH` (the scripts do this themselves).
- Gazebo's processes do not find each other on machines with several network interfaces:
  `export GZ_IP=127.0.0.1`.
- After extracting files with `tar`, use `tar -m` (or `touch` them): with the archive's old timestamps
  colcon may not rebuild.
- Never run two validation scripts at once: they share one ROS graph and spoil each other's runs (the
  Phase 9 scripts refuse to start in that case; the older ones do not check).

## 6. Clean-checkout check (Phase 10 M3)

```bash
bash tools/clean_checkout_check.sh          # report: /tmp/av_clean_$USER/check_report.txt
```

Clones the repository from GitHub into a new folder, builds and tests it in a clean environment (only
ROS and the CasADi libraries set up, nothing from an existing workspace), re-runs the bold rows of
section 2 and compares them with the committed files field by field (`tools/compare_results.py`; only
wall-clock timing columns are skipped), and regenerates `key_results.md`. `SKIP_BENCH=1` stops after the
tests. The outcome is recorded in `docs/validation_log.md`.
