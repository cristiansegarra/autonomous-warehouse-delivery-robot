# Autonomous Parts Delivery in a Simulated Manufacturing Warehouse

Cristian J. Segarra Marcucci  
EE 457 Robotics Fundamentals — University of North Dakota  
Fall 2026

## 1. Project overview

This project uses concepts covered in EE 457 to address a parts delivery problem in manufacturing. A differential-drive robot collects a simulated physical payload and delivers it to one of three workstations. The warehouse contains narrow aisles and two scripted forklifts that can block the robot's routes.

The controller combines A* path planning, artificial potential fields (APF), LiDAR-based localization, goal-aware blockage detection, finite state machine (FSM) recovery, and non-preemptive priority scheduling. When the exit remains blocked while the robot is carrying a payload, the proposed controller checks whether it can back out of the aisle and take another route. The baseline controller waits for its original route to clear. Both strategies use the same navigation controller and motion safety checks.

This project is for simulation only and was not tested on a physical robot. The report and appendix explain the design and experiments in more detail.

## 2. Requirements

The following software was used to develop and test the project:

| Component | Requirement |
|---|---|
| Operating system | Ubuntu 24.04 LTS (Noble) |
| ROS | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic |
| Python | Ubuntu system Python 3 (3.12 on Noble) |
| Build tools | colcon, setuptools, rosdep |
| ROS–Gazebo interface | `ros_gz_sim`, `ros_gz_bridge` |
| Numerical library | NumPy |
| Native Gazebo Python libraries | `gz.transport13`, `gz.msgs10` |

I used an Ubuntu virtual machine with four virtual CPUs and 8 GB of RAM. These are the VM settings used during development. Lower hardware requirements were not tested. A working Gazebo graphical environment is recommended. Slow simulation or high CPU usage can trigger sensor timeouts based on wall-clock time.

### 2.1 Check Ubuntu and install ROS 2 if needed

Use an Ubuntu 24.04 LTS desktop (native or VM) with internet access. All commands below are run inside Ubuntu, not Windows. Open a terminal with Ctrl+Alt+T; call this Terminal 1. Run one code block at a time and resolve errors before proceeding.

```bash
cat /etc/os-release
ls -l /opt/ros/jazzy/setup.bash
```

The Ubuntu codename should be `noble`. If the ROS setup file already exists, continue to Section 2.2. If it is missing, install ROS Jazzy as follows (based on the [official ROS installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)).

Check that the locale supports UTF-8:

```bash
locale
```

Only if a UTF-8 locale is missing, run:

```bash
sudo apt update
sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

Enable the Ubuntu Universe repository and install curl:

```bash
sudo apt update
sudo apt install software-properties-common curl
sudo add-apt-repository universe
```

Configure the ROS apt repository using the ROS apt-source package. This downloads the current repository configuration for Ubuntu Noble:

```bash
export ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -fL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
```

If the download succeeds, install the repository package:

```bash
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt upgrade
sudo apt install ros-jazzy-desktop
```

### 2.2 Install project dependencies (all users)

Install the ROS–Gazebo interface, development tools and Python library. Jazzy is paired with Gazebo Harmonic through the ROS vendor packages.

```bash
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-dev-tools python3-numpy unzip
source /opt/ros/jazzy/setup.bash
```

### 2.3 Verify Python imports before installing anything else

Run this complete block:

```bash
source /opt/ros/jazzy/setup.bash
python3 - <<'PY'
import rclpy
import numpy
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
print('Required Python imports are available.')
PY
```

Expected output:

```text
Required Python imports are available.
```

If all imports work, continue to Section 3. Do not install additional Gazebo packages. During development, the imports worked even though the standalone Gazebo Python apt packages could not be located.

Only if a Gazebo import fails, first check that the Jazzy vendor packages are installed and source the ROS environment again:

```bash
sudo apt install ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor
source /opt/ros/jazzy/setup.bash
```

Repeat the complete check:

```bash
source /opt/ros/jazzy/setup.bash
python3 - <<'PY'
import rclpy
import numpy
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
print('Required Python imports are available.')
PY
```

If the imports still fail, check availability of the matching standalone Harmonic bindings:

```bash
apt-cache policy python3-gz-transport13 python3-gz-msgs10
```

Only if both packages have an installation candidate and the installation does not require removing or replacing the working ROS–Gazebo stack, install them:

```bash
sudo apt install python3-gz-transport13 python3-gz-msgs10
```

Check again:

```bash
source /opt/ros/jazzy/setup.bash
python3 - <<'PY'
import rclpy
import numpy
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
print('Required Python imports are available.')
PY
```

If there are no candidates or the import check still fails, stop here. Check the [Gazebo Harmonic installation documentation](https://gazebosim.org/docs/harmonic/install_ubuntu/) and [ROS vendor package documentation](https://gazebosim.org/docs/harmonic/ros2_gz_vendor_pkgs/) before changing repositories. Do not mix Gazebo major versions or install an unrelated pip package named gz. The optional recovery steps above remain unverified.

## 3. Package organization and installation

The ROS package is `warehouse_robot`. This repository contains the package under `Source_Code/warehouse_robot/`. Use **Option C** in Section 3.2 for a clone or an extracted GitHub download. Options A and B apply to the separate `Warehouse_Robot_Source_Revised.zip` archive.

```text
warehouse_robot/
├── config/                 # Warehouse map and navigation locations
├── launch/                 # ROS 2 launch configurations
├── resource/               # ROS package resource marker
├── scripts/                # Controllers, diagnostics and experiment runners
├── warehouse_robot/        # Reusable Python algorithms
├── worlds/                 # Gazebo warehouse worlds and payload model
├── test/                   # ROS-generated package lint tests
├── results/                # Output directory for new runs
├── package.xml
├── setup.py
├── setup.cfg
├── PACKAGE_NOTES.md
└── SOURCE_VERIFICATION.txt
```

### 3.1 Create a separate workspace

**Terminal 1:** Check whether the intended workspace already exists:

```bash
ls -ld ~/warehouse_ws
```

If the directory is missing, create it using the command below. If it already exists, do not overwrite your existing project. Choose a new workspace or move the existing workspace to a separate backup first and keep the path consistent throughout these instructions.

Create the workspace:

```bash
mkdir -p ~/warehouse_ws/src
```

### 3.2 Copy the source package (choose one option only)

**Option A — Separate source ZIP in Ubuntu Downloads.** Copy `Warehouse_Robot_Source_Revised.zip` to your Ubuntu Downloads folder using your preferred transfer method. Verify and extract it:

```bash
ls -lh ~/Downloads/Warehouse_Robot_Source_Revised.zip
unzip ~/Downloads/Warehouse_Robot_Source_Revised.zip -d ~/warehouse_ws/src/
```

**Option B — VirtualBox shared folder.** If the Windows shared folder is already mounted at `/media/sf_VM_Shared`, place the ZIP in that folder. Use this block instead of Option A:

```bash
ls -lh /media/sf_VM_Shared/Warehouse_Robot_Source_Revised.zip
unzip /media/sf_VM_Shared/Warehouse_Robot_Source_Revised.zip -d ~/warehouse_ws/src/
```

**Option C — Extracted final submission or repository.** Open a terminal in the extracted project root (the folder containing `Source_Code`). Use this block instead of Options A and B:

```bash
cp -r Source_Code/warehouse_robot ~/warehouse_ws/src/
```

All users: verify the package is directly inside the workspace's source folder:

```bash
ls ~/warehouse_ws/src/warehouse_robot
ls ~/warehouse_ws/src/warehouse_robot/package.xml
```

The directory should contain `config`, `launch`, `scripts`, `warehouse_robot`, `worlds`, `package.xml`, and `setup.py`. Do not proceed if these files are missing.

### 3.3 Build the package

**Terminal 1:** Set up ROS and enter the workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/warehouse_ws
```

Check whether rosdep is initialized:

```bash
ls /etc/ros/rosdep/sources.list.d/20-default.list
```

If that file is missing and rosdep has never been initialized, run this command once. If it exists, skip the initialization:

```bash
sudo rosdep init
```

Update rosdep and install dependencies:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

Resolve any missing dependencies before proceeding. Build and verify the package:

```bash
colcon build --symlink-install --packages-select warehouse_robot
source install/setup.bash
ros2 pkg prefix warehouse_robot
```

Expected: one package finishes building successfully and the package prefix ends in `warehouse_ws/install/warehouse_robot` under your home directory.

Run the controllers directly with Python from the source directory; the package does not define ROS console-script entry points. The following procedures include the environment commands each time they are needed.

## 4. Quick component checks (no simulation)

**Terminal 1:** No Gazebo instance is needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
python3 scripts/test_astar.py
python3 scripts/test_scheduler.py
python3 scripts/test_replanning.py
```

Expected: A* 6/6, scheduler 7/7, replanning 4/4 (17 tests total). These are separate from the ROS lint tests in `test/`. If any component fails, investigate before starting Gazebo.

## 5. Run the integrated demonstration

Start with this demonstration to see the main features working together. In the following procedures, Terminal 1 is the manual Gazebo terminal and Terminal 2 is the controller/automated runner terminal. Use Ctrl+Alt+T to open a new terminal as needed.

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Start the experiment:

```bash
python3 scripts/run_monitored_experiment.py --scenario integrated_batch
```

The controller sets the forklift starting positions and executes the following jobs:

| Job | Station | Priority (1 = highest) | Arrival (simulation s) |
|---|---|---:|---:|
| J01 | A | 3 | 0 |
| J02 | B | 2 | 0 |
| J03 | C | 1 | 10 |

The expected execution order is B, C, A. Forklift 1 moves from y = 1.75 m to y = 4.50 m in 55 commanded steps of 0.05 m. The robot waits for pickup clearance, collects the payload, and later performs reverse recovery when the northern exit is blocked. The urgent request for C does not interrupt the active delivery to B.

A successful run reports:

```text
INTEGRATED BATCH RESULT: PASS
CONTROLLER RESULT: PASS
MONITORING RESULT: PASS
COLLISION-FREE RESULT: PASS
MONITORED EXPERIMENT RESULT: PASS
```

**Terminal 2 — Verify the results.** Run:

```bash
cat results/monitored_integrated_batch_results.json
cat results/integrated_batch_jobs.csv
cat results/integrated_batch_traffic.csv
```

Confirm `experiment_pass`, `controller_pass`, `monitoring_pass`, and `collision_free` are true, `collision_events` is zero, and all three jobs have `success=True` in order B, C, A. The original development run completed in 210.06 simulation seconds, with two waiting periods, one recovery backup and one replan. The new run may have different timings. The JSON simulation clock reading is not the mission duration. The detailed controller output is saved in `results/monitored_integrated_batch_controller.txt`; the other three output files are shown above.

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

## 6. Reproduce the formal strategy comparison

The comparison covers five traffic scenarios, with one valid trial per strategy in each scenario. All formal missions have a 90-s simulation-time limit. After five seconds of blockage at the loaded exit, the proposed strategy checks whether it can back up. The baseline keeps waiting.

| Scenario | Station | Traffic schedule |
|---|---|---|
| Clear | A | Forklifts parked outside the selected route |
| Temporary | C | Forklift 1 relocates from (0, 1.75) to (0, 4.50) at t = 1 s |
| Persistent | B | Forklift 1 remains at (0, 4.50) |
| Detour | B | Northern exit blocked; forklift 2 enters (2.75, 3.50) at t = 24 s and returns to its parked position at t = 54 s |
| Both blocked | B | Northern exit blocked; forklift 2 enters (0, 0) at t = 15 s and returns to its parked position at t = 27 s; forklift 1 moves to (-2.75, 0) at t = 40 s |

The listed times are scheduled from the start of the mission. The traffic scripts record when each command is sent and acknowledged. Appendix E documents the initial positions and validity checks; no additional setup from the appendix is needed. In these trials, forklifts are moved between fixed positions rather than driven continuously.

### 6.1 Clear and temporary blockage pairs

**Terminal 1:** If a manual Gazebo launch is still running, press Ctrl+C and wait for shutdown. Do not launch Gazebo manually for this pair.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

The runner creates separate trial folders and refuses to overwrite an existing one. If you are repeating this procedure and the previous run directory exists, move it to a timestamped backup first. Run this block only for a repeated run:

```bash
mkdir -p ~/warehouse_run_backups
if [ -d results/clear_temporary_run01 ]; then
    mv results/clear_temporary_run01 "$HOME/warehouse_run_backups/clear_temporary_$(date +%Y%m%d_%H%M%S)"
fi
```

Start the four trials:

```bash
python3 scripts/run_next_strategy_pairs.py \
  --only both --out results/clear_temporary_run01
```

The runner starts and closes a new Gazebo world for each trial. It already enables software rendering and waits for the required services and contact topics (up to 60 wall-clock seconds for initialization, then a 3-second settling delay). The robot may not move immediately. Do not manually operate Gazebo. The summary appears in Terminal 2, and detailed controller output is written to `experiment_log.txt` in each trial folder. For a live view while the runner is active, optionally open Terminal 3 and run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
tail -F results/clear_temporary_run01/clear_baseline/experiment_log.txt
```

Ctrl+C in Terminal 3 stops the log viewer only. The example watches the first trial; each of the four trials has its own log. The runner should finish with `All requested pairs finished.` and four completed deliveries with zero detected collisions.

To run only one scenario pair instead of all four, use one of the following optional commands after the full runner has finished. The timestamp makes a new output directory each time:

```bash
python3 scripts/run_next_strategy_pairs.py --only clear \
  --out "results/clear_$(date +%Y%m%d_%H%M%S)"
```


```bash
python3 scripts/run_next_strategy_pairs.py --only temporary \
  --out "results/temporary_$(date +%Y%m%d_%H%M%S)"
```

### 6.2 Persistent blockage pair

#### 6.2.1 Baseline

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

If repeating the baseline, preserve the earlier directory before creating a new one. Run this block (it does nothing to the directory if it does not exist):

```bash
mkdir -p ~/warehouse_run_backups
if [ -d results/persistent_baseline_run01 ]; then
    mv results/persistent_baseline_run01 "$HOME/warehouse_run_backups/persistent_baseline_$(date +%Y%m%d_%H%M%S)"
fi
```

Run the baseline:

```bash
mkdir -p results/persistent_baseline_run01
python3 -u scripts/test_strategy_comparison.py \
  --strategy baseline --out results/persistent_baseline_run01 \
  2>&1 | tee results/persistent_baseline_run01/experiment_log.txt
```

The robot should wait until the 90-s mission timeout without a detected collision. This is the expected baseline outcome, not a failed installation. Inspect the saved trial:

```bash
cat results/persistent_baseline_run01/trial.json
```

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

#### 6.2.2 Proposed strategy

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Preserve any earlier proposed run before starting:

```bash
mkdir -p ~/warehouse_run_backups
if [ -d results/persistent_proposed_run01 ]; then
    mv results/persistent_proposed_run01 "$HOME/warehouse_run_backups/persistent_proposed_$(date +%Y%m%d_%H%M%S)"
fi
```

Run the proposed strategy:

```bash
mkdir -p results/persistent_proposed_run01
python3 -u scripts/test_strategy_comparison.py \
  --strategy proposed --out results/persistent_proposed_run01 \
  2>&1 | tee results/persistent_proposed_run01/experiment_log.txt
```

The robot should wait five simulation seconds, back out, replan and complete delivery to Station B. Inspect the saved trial:

```bash
cat results/persistent_proposed_run01/trial.json
```

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

### 6.3 Detour and both-blocked pairs

**Terminal 1:** Confirm the manual Gazebo launch has stopped. Leave Terminal 1 idle; do not start a world manually.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Preserve any earlier run directory before starting:

```bash
mkdir -p ~/warehouse_run_backups
if [ -d results/detour_both_blocked_run01 ]; then
    mv results/detour_both_blocked_run01 "$HOME/warehouse_run_backups/detour_both_blocked_$(date +%Y%m%d_%H%M%S)"
fi
```

Start the four trials:

```bash
python3 scripts/run_final_strategy_pairs.py \
  --only both --out results/detour_both_blocked_run01
```

The runner launches and shuts down Gazebo automatically. It runs the both-blocked pair first, followed by the detour pair. The expected outcomes are two completed both-blocked deliveries, a valid detour baseline timeout and a completed detour proposed delivery. All should have zero detected collisions. If the runner stops unexpectedly, inspect the trial's `experiment_log.txt` and `gazebo_launch.txt` before rerunning. A `FileExistsError` means a trial directory already exists; preserve the old run using the backup block above, then repeat the command. Never delete original experimental evidence to rerun a test.

Optional live log (Terminal 3):

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
tail -F results/detour_both_blocked_run01/both_blocked_baseline/experiment_log.txt
```

Press Ctrl+C in Terminal 3 to stop viewing the log. The summary appears in Terminal 2. To run only one scenario pair, optionally use one of these commands in Terminal 2 after the full runner finishes:

```bash
python3 scripts/run_final_strategy_pairs.py --only detour \
  --out "results/detour_$(date +%Y%m%d_%H%M%S)"
```


```bash
python3 scripts/run_final_strategy_pairs.py --only both_blocked \
  --out "results/both_blocked_$(date +%Y%m%d_%H%M%S)"
```

The extended and final controller scripts also support individual manual trials (`--scenario`, `--strategy`, `--out`); the automated runners are the recommended way to reproduce these pairs.

### 6.4 Review the outputs

**Terminal 2:** Inspect the ten trial JSON files from the full runs:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
for file in results/clear_temporary_run01/*/trial.json \
            results/persistent_baseline_run01/trial.json \
            results/persistent_proposed_run01/trial.json \
            results/detour_both_blocked_run01/*/trial.json
do
    echo "========== $file =========="
    cat "$file"
    echo
done
```

If a different output directory was used, substitute its name in the loop. Ten trial files should be displayed. Check for missing files or errors before comparing the results.

Each trial folder contains `trial.json`, pose measurements, traffic setup records and, where recorded, final forklift poses. Automated runs also save `experiment_log.txt` and `gazebo_launch.txt`. A setup failure may instead produce `setup_error.json`.

In `trial.json`, inspect `outcome`, `delivery_success`, `mission_sim_s`, `wait_s`, `recovery_backups`, `replans`, `monitoring_pass`, `actual_final_distance_to_station_m`, and `contact_monitor.collision_events`. The extended and final runners also record `scenario_valid` and traffic event information; the manual persistent trials do not contain a `scenario_valid` field. A successful delivery must complete before 90 simulation seconds, meet the 0.25 m pickup and final ground-truth destination tolerances, detach the payload, and pass independent monitoring without detected obstacle collisions.

The recorded results were:

| Scenario | Baseline outcome / time (s) | Proposed outcome / time (s) |
|---|---|---|
| Clear | Completed / 52.072 | Completed / 51.984 |
| Temporary | Completed / 42.016 | Completed / 41.838 |
| Persistent | Timeout / 90.590 | Completed / 65.316 |
| Detour | Timeout / 90.640 | Completed / 77.124 |
| Both blocked | Completed / 63.914 | Completed / 73.158 |

The baseline completed 3/5 deliveries and the proposed strategy completed 5/5. Total obstacle waiting decreased from 178.414 s to 37.258 s. The maximum actual error among the eight successful deliveries was 6.86 cm. No obstacle collision events were detected in the ten valid formal trials. The timeout durations include the time needed to stop the trial. Only one valid trial was run for each strategy in each scenario, so these results do not establish statistical reliability.

## 7. Additional validation tests

These tests can be run after the main demonstration and formal evaluation. Each uses a fresh monitored warehouse. They are separate diagnostic experiments, not additional formal comparison trials. The older motion, loading and localization scripts are retained for reference; use the monitored world for the procedures below.

### 7.1 Collision monitor validation

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Run the deliberate-contact validation:

```bash
python3 scripts/test_collision_monitor.py
```

This intentionally causes forklift contact to verify that the monitor detects and groups events. It is not a test of collision avoidance. Expected markers: `BASELINE RESULT: PASS`, `EVENT GROUPING RESULT: PASS`, `MONITOR TEST RESULT: PASS`. Inspect the results:

```bash
cat results/collision_monitor_results.json
```

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

### 7.2 Beyond-goal blockage

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Run the monitored test:

```bash
python3 scripts/run_monitored_experiment.py --scenario beyond_goal
```

The obstacle beyond the pickup goal should not block delivery. Expect Station C completed, zero blocked scans, zero WAIT activations and zero replans. The revised diagnostic uses synchronized scans and robust matching; its earlier version failed twice during verification.

Expected output:

```text
BEYOND-GOAL TEST RESULT: PASS
CONTROLLER RESULT: PASS
MONITORING RESULT: PASS
COLLISION-FREE RESULT: PASS
MONITORED EXPERIMENT RESULT: PASS
```

Inspect the saved controller and monitoring results:

```bash
cat results/monitored_beyond_goal_controller.txt
cat results/monitored_beyond_goal_results.json
```

Confirm `experiment_pass` is true and no obstacle collision events were detected. Preserve any failed results before attempting a rerun.

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

### 7.3 Standalone persistent blockage

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Run the monitored test:

```bash
python3 scripts/run_monitored_experiment.py --scenario persistent
```

Expect a five-second wait, one recovery backup, one replan and delivery to Station B.

Expected output:

```text
RECOVERY TEST RESULT: PASS
CONTROLLER RESULT: PASS
MONITORING RESULT: PASS
COLLISION-FREE RESULT: PASS
MONITORED EXPERIMENT RESULT: PASS
```

Inspect the saved controller and monitoring results:

```bash
cat results/monitored_persistent_controller.txt
cat results/monitored_persistent_results.json
```

Confirm `experiment_pass` is true and no obstacle collision events were detected. Preserve any failed results before attempting a rerun.

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

### 7.4 Standalone both-blocked safety

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Run the monitored test:

```bash
python3 scripts/run_monitored_experiment.py --scenario both_blocked
```

Both exits should be detected as blocked. Expect five seconds of SAFE_HOLD with the payload attached, no recovery backup or committed replan, and no completed delivery. This is a successful safety test, not the formal both-blocked comparison.

Expected output:

```text
SAFETY TEST RESULT: PASS
CONTROLLER RESULT: PASS
MONITORING RESULT: PASS
COLLISION-FREE RESULT: PASS
MONITORED EXPERIMENT RESULT: PASS
```

Inspect the saved controller and monitoring results:

```bash
cat results/monitored_both_blocked_controller.txt
cat results/monitored_both_blocked_results.json
```

Confirm `experiment_pass` is true and no obstacle collision events were detected. Preserve any failed results before attempting a rerun.

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

### 7.5 Moving forklift traffic

**Terminal 1 — Start a fresh warehouse.** Open Terminal 1 if it is not already open. Make sure any previous Gazebo launch has stopped. Source the environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
```

If using VirtualBox, enable software rendering before launching Gazebo. Native Ubuntu users can skip this command unless they experience a black viewport.

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

Start Gazebo:

```bash
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Wait until the warehouse and robot are visible and simulation time is advancing. Do not move the robot or forklifts manually. Leave Terminal 1 running.

**Terminal 2 — Prepare the controller terminal.** Open a second terminal if needed. Run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
```

Back up the results directory before running the controller, since monitored tests use fixed filenames. This also works on a first run.

```bash
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

Run the monitored test:

```bash
python3 scripts/run_monitored_experiment.py --scenario moving_traffic
```

Expect the robot to wait for clearance confirmed by three LiDAR scans, then complete delivery to Station C without replanning. The forklift completes its scheduled motion; this test uses a different traffic schedule from the integrated demonstration.

Expected output:

```text
MOVING TRAFFIC TEST RESULT: PASS
CONTROLLER RESULT: PASS
MONITORING RESULT: PASS
COLLISION-FREE RESULT: PASS
MONITORED EXPERIMENT RESULT: PASS
```

Inspect the saved controller and monitoring results:

```bash
cat results/monitored_moving_traffic_controller.txt
cat results/monitored_moving_traffic_results.json
cat results/moving_traffic_trajectory.csv
```

Confirm `experiment_pass` is true and no obstacle collision events were detected. Preserve any failed results before attempting a rerun.

**Terminal 1 — Stop Gazebo.** After the controller finishes, return to Terminal 1 and press **Ctrl+C**. Wait for Gazebo to close completely and the terminal prompt to return before starting the next experiment.

## 8. Main functions and controller files

The reusable algorithms are in `warehouse_robot/warehouse_robot/`, and the executable scripts are in `warehouse_robot/scripts/`.

| Module or script | Key functions and purpose |
|---|---|
| `astar_planner.py` | `AStarPlanner.plan()` searches a four-neighbor occupancy grid. `is_free()` checks obstacle clearance and temporary blocked segments; `corners()` extracts turning waypoints. |
| `safe_route_planner.py` | `SafeRoutePlanner.is_free()` adds designated travel-lane restrictions for alternative routes. |
| `blockage_detector.py` | `BlockageDetector.inspect()` transforms LiDAR points into map coordinates and checks whether the current goal is blocked. |
| `localization.py` | `ScanMatcher.search()` compares candidate poses with known obstacle surfaces; `match()` performs the wider standalone search. |
| `job_scheduler.py` | `JobScheduler.submit()`, `dispatch()`, and `finish()` manage pending jobs, active deliveries and results. |
| `scripted_traffic.py` | `ScriptedTraffic.set_pose()` requests forklift position changes through Gazebo Transport. |
| `collision_monitor.py` | `contact_callback()`, `clock_callback()`, `check_health()`, and `summary()` process contacts, group events and check monitor operation. |
| `test_navigation.py` | `potential_field()` calculates the attraction and repulsion vectors; `navigate()` follows a waypoint with motion guards. |
| `test_reverse.py` | `reverse_to()` controls reverse movement along the aisle without an in-place turn. |
| `test_dynamic_delivery.py` | Extends the delivery controller with physical payload creation, attachment and detachment. |
| `test_multistation.py` | Configures delivery routes and loaded/unloaded motion restrictions for different stations. |
| `test_localized_delivery.py` | `odometry_at()` interpolates the odometry pose at a scan timestamp; `process_scan()` applies two-stage localization and updates the map correction. |
| `test_beyond_goal.py` | Uses synchronized pickup blockage checks and robust scan matching to verify goal-aware detection. |
| `test_persistent_blockage.py` | `inspect_route()`, `wait_for_clearance()`, `update_blocked_segments()`, and `execute_delivery()` implement persistent blockage recovery. |
| `test_strategy_comparison*.py` | Select the baseline or proposed strategy, configure matched traffic, and record formal results. |
| `test_integrated_batch.py` | `update_traffic()`, `configure_job()`, and `execute_delivery()` combine recovery, scripted traffic and priority scheduling. |
| `run_monitored_experiment.py` | Runs a controller while independently monitoring obstacle contacts. |

## 9. Configuration parameters

The warehouse map is in `config/warehouse_layout.json`, and the simulated geometry is in `worlds/warehouse_monitored.sdf`. To change the layout, update the map, world, navigation locations, controller routes, and scripted traffic together. Changing the JSON alone is not enough.

| Location | X (m) | Y (m) |
|---|---:|---:|
| Staging | 0 | 0 |
| Pickup | 0 | 2.75 |
| Station A | -2.75 | 2.75 |
| Station B | 2.75 | 5.50 |
| Station C | 2.75 | 0 |

| Parameter | Final setting | Source |
|---|---|---|
| Grid resolution | 0.25 m | `config/warehouse_layout.json` |
| Unloaded / loaded planner clearance | 0.32 / 0.40 m | Planner and delivery controllers |
| LiDAR | 360 samples, 10 Hz | `worlds/warehouse_monitored.sdf` |
| LiDAR forward offset | 0.10 m | `test_navigation.py`, world |
| Odometry frequency | 20 Hz | `worlds/warehouse_monitored.sdf` |
| Payload mass | 0.75 kg | `worlds/payload.sdf` |
| APF gain / influence distance | 0.08 / 0.75 m | `test_navigation.py` |
| APF repulsion range | 0.05 < distance < 0.75 m | `test_navigation.py` |
| Maximum forward / reverse speed | 0.35 / 0.25 m/s | Navigation and reverse controllers |
| Forward tracking angular gain / limit | 1.5 / 0.35 rad/s limit | `test_navigation.py` |
| Waypoint tolerance | 0.06 m | Navigation and reverse controllers |
| Goal tolerance | 0.25 m | Delivery and experiment controllers |
| Blockage corridor half-width / goal margin | 0.35 / 0.35 m | `blockage_detector.py` |
| Minimum blocking measurements | 3 | `blockage_detector.py` |
| Clearance confirmation | 3 consecutive clear scans | Recovery controllers |
| Robust residual trimming | 20% | Formal and integrated controllers |
| Map agreement | At least 75% within 0.12 m | `localization.py`, final controllers |
| Maximum accepted RMS matching residual | 0.08 m | `test_localized_delivery.py` |
| Minimum scan matching interval | 0.25 simulation s | `test_localized_delivery.py` |
| Sensor age limit | 0.50 wall-clock s | `test_navigation.py` |
| Localization correction age limit | 2 wall-clock s | `test_localized_delivery.py` |
| Loaded recovery wait | 5 simulation s | Recovery and formal controllers |
| Integrated initial pickup wait | 12 simulation s | `test_integrated_batch.py` |
| Formal / integrated individual mission limit | 90 / 110 simulation s | Formal and integrated controllers |
| Integrated return-to-start limit | 60 simulation s | `test_integrated_batch.py` |
| Collision grouping interval | 0.10 simulation s | `collision_monitor.py`, experiment runners |

The standalone `ScanMatcher` class has trimming disabled by default. The diagnostic and delivery controllers configure it, and the final formal and integrated controllers enable robust trimming. To reproduce the results, keep the same thresholds and traffic schedules for both strategies. See the appendix for additional settings.

### ROS–Gazebo topics

| Topic | Message | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS to Gazebo |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo to ROS |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo to ROS |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo to ROS |
| `/payload/attach` | `std_msgs/msg/Empty` | ROS to Gazebo |
| `/payload/detach` | `std_msgs/msg/Empty` | ROS to Gazebo |
| `/payload/state` | `std_msgs/msg/String` | Gazebo to ROS |

The collision monitor subscribes directly to eight Gazebo contact topics under `/evaluation/contacts/`. It does not provide navigation input. Ground truth is used for experiment setup checks and evaluation, not for route decisions.

## 10. Troubleshooting

### 10.1 Gazebo opens with a black viewport

In VirtualBox, the simulator can run even when the 3D view is black. A possible cause is the virtual graphics driver and OGRE2. If a controller is active, stop it with Ctrl+C in Terminal 2 first. Then stop Gazebo with Ctrl+C in Terminal 1 and wait for it to close. In Terminal 1, run:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

Check that the warehouse and robot are visible and simulation time is advancing before starting a controller. Software rendering uses the CPU and may slow the simulation. The automated runners already set this option. To restore default rendering, stop Gazebo with Ctrl+C in Terminal 1 and run:

```bash
unset LIBGL_ALWAYS_SOFTWARE
```

### 10.2 ROS package or Python imports not found

In the affected terminal, source the environments and verify the package:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
ros2 pkg prefix warehouse_robot
```

Check the Python dependencies:

```bash
source /opt/ros/jazzy/setup.bash
python3 - <<'PY'
import rclpy
import numpy
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
print('Required Python imports are available.')
PY
```

If dependencies are missing, resolve them before running another test. Do not replace a working Gazebo major version or use pip to install an unrelated gz package.

### 10.3 Initialization, stale sensors or missing topics

Stop the controller and Gazebo if running, then launch a fresh monitored world. In Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch warehouse_robot warehouse_monitored.launch.py
```

With Gazebo running, open Terminal 3. Check that the simulation is not paused and the required services and topics exist:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
ros2 topic list
ros2 topic echo /clock --once
ros2 topic info /payload/state
gz topic -l
gz service -l
gz model -m delivery_robot --pose
```

The monitored world should expose `/world/warehouse/set_pose` and eight contact topics. To check LiDAR messages, run the following command separately. Press Ctrl+C once the rate is displayed:

```bash
ros2 topic hz /scan
```

Then check odometry and press Ctrl+C again:

```bash
ros2 topic hz /odom
```

If the simulation runs slowly, close unnecessary programs and check VM resources. Do not disable the sensor watchdog or force robot movement. If a previous Gazebo world remains active, stop the launch in its original terminal and confirm its world service has disappeared before running an automated experiment.

### 10.4 Output directories and expected failures

The automated runners intentionally refuse to overwrite existing trial folders. For example, to repeat the clear/temporary pair with a new directory, ensure Gazebo is closed and run in Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
python3 scripts/run_next_strategy_pairs.py \
  --only both --out "results/clear_temporary_$(date +%Y%m%d_%H%M%S)"
```

Before repeating any monitored test with fixed output filenames, preserve the current results in Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/warehouse_ws/install/setup.bash
cd ~/warehouse_ws/src/warehouse_robot
mkdir -p ~/warehouse_run_backups
cp -a results "$HOME/warehouse_run_backups/results_$(date +%Y%m%d_%H%M%S)"
```

If a trial fails, read its controller log and JSON before retrying. A baseline timeout in persistent or detour is expected; a standalone both-blocked safety test is expected to finish without a delivery. These outcomes are different from an initialization or monitoring failure. Do not discard a valid timeout. When no route is available, the robot should remain stopped rather than force movement.

## 11. Experimental data and verification status

The experimental data is stored separately from the source code. The report uses the original formal trial JSON files and `Warehouse_Formal_Results.csv`. The successful integrated run is documented by its original terminal log and the job and traffic records recovered from it. A later failed initialization attempt is kept separately. Only logged traffic checkpoints were recovered. Missing trajectory measurements and ground-truth positions for the integrated deliveries are not included.

The revised source package retains the original formal and integrated controllers and simulation files. During verification, the package built successfully in a separate workspace, all 17 component tests passed, the integrated demonstration completed all three jobs, and all ten formal trials reproduced the expected outcomes. The collision-monitor validation and the standalone persistent, both-blocked and moving-traffic tests also passed. The older beyond-goal diagnostic failed twice with an unexpected blockage before pickup. I updated that diagnostic to use synchronized LiDAR and odometry and the robust matching settings already used in the final controllers. It then passed with 106 beyond-goal scans, zero blocked scans, zero waits and zero detected collisions. Both changes were made together, so their individual effects were not isolated. These reruns are verification runs and do not replace the original report data.

A final reproducibility verification was performed on a separate Ubuntu 24.04 LTS installation using the revised README instructions, ROS 2 Jazzy, and Gazebo Harmonic. All required dependencies were installed successfully, the package built without errors, and all 17 component tests passed (6 planning, 7 scheduling, and 4 replanning tests). The integrated demonstration completed all three deliveries in the B, C, A sequence in 207.43 simulation seconds, with two waiting periods, one recovery backup, and one replan. All ten formal trials reproduced the expected outcomes, with success rates of 60% for the baseline and 100% for the proposed controller and zero detected obstacle collisions. All five additional validation tests passed, including the beyond-goal diagnostic, which detected the obstacle in 103 of 103 inspected scans without triggering blockage, waiting, replanning, or detected collisions. No additional technical corrections were required. These verification results do not replace the original experimental measurements presented in the report and technical appendix.

The robot uses a known map, and forklift traffic is scripted. The five scenario pairs were not repeated with different maps or random seeds. The contact monitor detects contacts reported by the configured sensors, but does not verify continuous geometric clearance or certify safety. See the report and appendix for more details.

## 12. Additional information

- [ROS 2 Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Installing Gazebo with ROS](https://gazebosim.org/docs/harmonic/ros_installation/)
- [Gazebo Harmonic Ubuntu installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)
- [Gazebo Transport 13 Python support](https://gazebosim.org/api/transport/13/python.html)

This package contains the source code and instructions needed to run the project. A project-wide open-source license has not been selected. Existing third-party notices remain in the source files.
