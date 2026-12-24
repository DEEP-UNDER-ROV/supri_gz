# SUPRI Gazebo Simulation & Remote Pilot Training (supri_gz)

Standalone **4-level underwater ROV pilot-training simulator** and **SUPRI Gazebo simulation package (rov_sim)** built on **Gazebo Harmonic (gz-sim8)**, **ArduSub SITL (Ardusupri)**, and **QGroundControl**.

| Hero Arena (level:=4 scale:=big ship_model:=fuel) | udin_rov_pilot ROV & Physical Tether |
|---|---|
| ![Pilot Training World (Level 4, big, aggressive Fuel terrain & PBR shipwreck)](docs/images/pilot_training_world.jpg) | ![udin_rov_pilot ROV close-up](docs/images/pilot_training_rov.jpg) |

---

## Lightweight Repository Layout

This repository ships as a **single ROS 2 rov_sim package** at the root to stay as light as possible:

- **One git submodule (thirdparty/Ardusupri):** only the custom SUPRI ArduSub SITL firmware (pid_att branch) is linked as a submodule; thirdparty/COLCON_IGNORE keeps colcon from scanning internal ArduPilot ROS tools.
- **Vendored ArduPilotPlugin (plugins/ardupilot_plugin/):** compiled directly inside rov_sim (~116 KB C++), removing the ~83 MB ardupilot_gazebo submodule dependency.
- **Offline training assets (models/training/):** compact procedural rocks, reef corals, arch, marker, clump weight, and lightweight trawler mesh (< 1 MB total).
- **Optional Fuel PBR shipwreck & terrain (ship_model:=fuel):** cached locally on demand under ~/.cache/rov_sim from your local Gazebo Fuel cache (~/.gz/fuel) and kept strictly outside git.

---

## Training Levels & Default Previews

Every level uses scale:=mini, ship_model:=local, terrain:=contour, and terrain_intensity:=aggressive by default, populated with craggy multi-boulder reef clusters and visual-only procedural coral colonies (coral_staghorn, coral_table, coral_brain).

| Level 1 — Rocks & Cable Corridor (level:=1) | Level 2 — Wreck Perimeter Inspection (level:=2) |
|---|---|
| ![Level 1 default world](docs/images/level1_default.jpg) | ![Level 2 default world](docs/images/level2_default.jpg) |
| **Level 3 — Reef-Ringed Wreck & Tether (level:=3)** | **Level 4 — End-to-End Mission (level:=4)** |
| ![Level 3 default world](docs/images/level3_default.jpg) | ![Level 4 default world](docs/images/level4_default.jpg) |

### Level & Scale Matrix

| Level | Mission | Default Visibility | Current | Tether | Sediment Plume | Par / Max Time (mini / big) |
|---|---|---|---|---|---|---|
| 1 | Rocks + subsea cable corridor (4 gates) | clear | 0.0 m/s | off | off | 120/240 s / 150/300 s |
| 2 | Sunken wreck 360° perimeter inspection | murky | 0.20 m/s (90°) | off | on | 150/300 s / 180/360 s |
| 3 | Reef-ringed wreck orbit + tether unwind (<= 0.6 turns) | murky | 0.25 m/s (90°) | on | on | 180/360 s / 220/420 s |
| 4 | Full end-to-end mission: rocks/cable -> orbit -> return (x <= 1.5 m) | heavy | 0.35 m/s + gust | on | on | 240/450 s / 300/540 s |

- scale:=mini *(default)*: compact arena (10 m wreck, 30–32 m tether) with uniform tether link lengths.
- scale:=big: scaled-up arena (18 m / 1.8× wreck, 45–55 m tether) with graded tether links (2.4 m anchor end -> 0.9 m ROV end).

---

## Quick Start & Installation

Tested on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**.

### 1. Clone

**Option A — Standalone directory:**

```bash
git clone --recursive https://github.com/DEEP-UNDER-ROV/supri_gz.git ~/supri_gz
cd ~/supri_gz
```

**Option B — Inside an existing ROS 2 workspace (e.g., for MAVROS / software integration):**

```bash
git clone --recursive https://github.com/DEEP-UNDER-ROV/supri_gz.git ~/ros2_ws/src/supri_gz
cd ~/ros2_ws
```

### 2. Install Dependencies

Run ./setup.sh inside the supri_gz root, or install packages manually:

```bash
sudo apt-get update
sudo apt-get install -y \
    build-essential git rsync ccache \
    python-is-python3 python3-dev python3-pip pipx python3-rosdep \
    libxml2-dev libxslt1-dev libunwind-dev libgz-sim8-dev libgz-rendering8-dev \
    rapidjson-dev libopencv-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-good gstreamer1.0-plugins-ugly \
    python3-gi gir1.2-gstreamer-1.0 python3-opencv python3-numpy

sudo rosdep init || true
rosdep update
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths . --ignore-src -r -y

python3 -m pip install --user --break-system-packages \
    "future>=1.0.0" "empy==3.3.4" pexpect pymavlink
pipx install MAVProxy || pipx upgrade MAVProxy
pipx ensurepath
```

Note: setup.sh and the commands above already cover ArduSub SITL build prerequisites on Ubuntu 24.04 (noble). Do not run thirdparty/Ardusupri/Tools/environment_install/install-prereqs-ubuntu.sh on Ubuntu 24.04 because it predates noble PEP 668 (--break-system-packages).

### 3. Build

Always source ROS 2 Jazzy before running colcon build (and in new terminals before launching). In zsh, use setup.zsh instead of setup.bash (sourcing setup.bash in zsh from the repo root accidentally sources ./setup.sh in a loop). On first build (BUILD_ARDUSUB_SITL=ON by default), colcon configures and compiles ArduSub SITL via waf alongside the rov_sim C++ plugins and ROS 2 nodes:

```bash
# Standalone (inside ~/supri_gz)
source /opt/ros/jazzy/setup.bash   # or setup.zsh in zsh
colcon build --base-paths .
source install/setup.bash          # or setup.zsh in zsh

# Or inside ~/ros2_ws
source /opt/ros/jazzy/setup.bash   # or setup.zsh in zsh
colcon build --packages-up-to rov_sim
source install/setup.bash          # or setup.zsh in zsh
```

For fast rebuilds after ArduSub SITL is already compiled:

```bash
source /opt/ros/jazzy/setup.bash   # or setup.zsh in zsh
colcon build --base-paths . --cmake-args -DBUILD_ARDUSUB_SITL=OFF
```

If you previously ran colcon build without sourcing ROS 2 and hit ModuleNotFoundError: No module named 'ament_package', clear the stale CMake cache once and rebuild:

```bash
rm -rf build install log
source /opt/ros/jazzy/setup.bash   # or setup.zsh in zsh
colcon build --base-paths .
```

If ros-jazzy-ros-gz-bridge overrides GZ_CONFIG_PATH and causes gz sim to exit 255, prepend /usr/share/gz:

```bash
export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH:-}"
```

### 4. Launch

**4-level pilot training simulator:**

```bash
ros2 launch rov_sim pilot_training.launch.xml level:=1
```

**Standard udin_rov simulation (general Gazebo + SITL without training arena):**

```bash
ros2 launch rov_sim rov_sim.launch.xml
```

---

## QGroundControl Setup

1. **Video:** Open **Application Settings → Video**, set **Video Source** to **UDP h.264 Video Stream**, and set **UDP Port** to 5600 (qgc_video_port). The 640×360 @ 20 Hz stream is encoded with software x264enc and includes the burned-in scoring HUD (hud_overlay:=true).
2. **MAVLink:** With the default use_mavros:=false, QGC connects directly to ArduSub SITL on UDP 14550 and receives grader STATUSTEXT alerts on the same port. With use_mavros:=true (requires rov_mavros in the workspace), MAVROS owns UDP 14550 and forwards GCS traffic to UDP 19555 (qgc_mavlink_port switches automatically to 19555).

---

## Environment, Terrain & Optional Fuel Models

- ship_model:=local|fuel: local *(default)* uses a 100% offline lightweight trawler mesh; fuel extracts a PCA-aligned PBR hull once to ~/.cache/rov_sim/fuel_sunken_ship_v1.obj from a locally cached OpenRobotics OceanFloorShipwreck model under ~/.gz/fuel while preserving deterministic box colliders (zero runtime network downloads and nothing added to git).
- terrain:=auto|contour|fuel|flat: auto *(default)* selects fuel when ship_model:=fuel, otherwise contour. contour generates procedural corridor hills, around-ship ridges, and 6.5–18 m surrounding underwater mountains; fuel crops and caches Ground + Rock meshes (~/.cache/rov_sim/fuel_terrain_v1_{ground,rock}.obj) from the local OceanFloorShipwreck cache; flat uses a flat seabed plane for lightest physics load. Course rocks, cable waypoints, markers, and corals drape onto the active terrain automatically.
- terrain_intensity:=auto|gentle|aggressive: applies to **both** contour and fuel modes (auto resolves to aggressive). Steepens hills along the corridor, tightens the flat clearance pad around the wreck, and raises ridges inside the around-ship orbit band; pass terrain_intensity:=gentle for flatter beginner relief (identical mesh size and RTF).
- **Coral reefs & rock clusters:** Each level populates craggy, basalt/moss-textured rock boulders across the valley and around the wreck alongside batched visual-only coral colonies (coral_staghorn, coral_table, coral_brain inside a single static coral_reef_flora model with zero collision overhead).

### How to Get the Optional Fuel Model (OceanFloorShipwreck)

ship_model:=fuel and terrain:=fuel read OpenRobotics' OceanFloorShipwreck model from your local Gazebo Fuel cache (~/.gz/fuel) without runtime downloads and without bloating git.

1. **Download once to your local Fuel cache:**

```bash
gz fuel download -v 4 -u https://fuel.gazebosim.org/1.0/OpenRobotics/models/OceanFloorShipwreck
```

*(Alternatively, launching ros2 launch rov_sim rov_sim.launch.xml world:=shipwreck once while online also downloads the model into ~/.gz/fuel.)*

2. **Verify the cached Collada mesh is present:**

```bash
ls ~/.gz/fuel/*/openrobotics/models/oceanfloorshipwreck/*/meshes/underwaterworld.dae
```

3. **Run with ship_model:=fuel:** on first launch, generate_training_world.py automatically extracts PCA-aligned PBR OBJ meshes once into ~/.cache/rov_sim/ (fuel_sunken_ship_v1.obj, fuel_terrain_v1_ground.obj, fuel_terrain_v1_rock.obj), after which launches run 100% offline. Optional environment overrides: GZ_FUEL_CACHE_PATH (default ~/.gz/fuel) and XDG_CACHE_HOME (default ~/.cache).

---

## Automated Grading, Scoring & HUD

- **State machine:** READY -> ACTIVE -> PASSED | FAILED (or FREE when grading:=false).
- **Scoring:** starts at 100 (A >= 90, B >= 75, C >= 60, FAIL < 60 or hard fail):
  - **Collisions:** 1.5 s debounce, -10 pts per hit (seabed, ship, rock, obstacle); hard fail after max_hits (5, so the 6th hit fails).
  - **Overtime:** -0.25 pt/s past par_time_s (capped at -20); hard fail past max_time_s.
  - **Cable & gates (L1, L4):** sequential gate clearance plus cable RMS tracking error beyond the 0.8 m free band (-5 pt/m, capped at -15).
  - **Wreck inspection (L2–L4):** 8-sector hull-OBB orbit within 1.5–6.0 m standoff.
  - **Tether (L3–L4):** unwind to <= 0.6 net turns (-10 pts if exceeded); snag stall warning at 8 s and hard fail at 20 s.
  - **Return-to-start (L4):** return inside x <= 1.5 m.
- **Telemetry & logs:** burned-in HUD on the QGC H.264 stream (hud_overlay:=true), MAVLink STATUSTEXT alerts (compid=191), and atomic per-run JSON + summary.csv reports saved to ~/.ros/pilot_training_runs/.

---

## Key Launch Arguments

| Argument | Default | Options / Notes |
|---|---|---|
| level | 1 | 1 \| 2 \| 3 \| 4 |
| scale | mini | mini \| big |
| visibility | "" | clear \| murky \| heavy (empty inherits level preset) |
| current_speed | "" | Base water current speed in m/s (empty inherits level preset) |
| current_dir | "" | Water current heading in degrees in world XY plane (empty defaults to 90.0) |
| current_gust | "" | true \| false (±15% slow sinusoidal gusts; empty inherits level preset) |
| use_tether | "" | true \| false (enable physical tether chain; empty inherits level preset) |
| tether_links | 30 | Physics link budget, clamped to [8, 60] |
| tether_mode | "" | uniform \| graded (empty inherits scale preset) |
| tether_length, tether_seg_len | "" | Override total tether length or fixed segment length (m) |
| depth_fog | false | Opt-in Beer-Lambert RGB-D spectral depth fog |
| hud_overlay | true | Burned-in OpenCV scoring HUD on QGC stream |
| sediment_plume / sediment_mode | auto / hybrid | auto\|true\|false; hybrid\|3d\|2d |
| grading | true | Enable automated scoring, alerts, and run logs |
| gui_mode | fpv_chase | fpv_chase \| chase \| headless |
| ship_model | local | local (offline mesh) \| fuel (locally cached OceanFloorShipwreck PBR mesh) |
| terrain | auto | auto (fuel when ship_model:=fuel, else contour) \| contour \| fuel \| flat |
| terrain_intensity | auto | auto (aggressive) \| gentle \| aggressive (hills through corridor and around wreck in both contour & fuel modes) |
| use_gz / use_sitl / use_mavros | true / true / false | Split Gazebo vs SITL terminals or optionally start MAVROS |
| qgc_video_port / qgc_mavlink_port | 5600 / auto | auto resolves to 14550 direct or 19555 with MAVROS |
| log_dir | "" | Output folder (empty defaults to ~/.ros/pilot_training_runs) |

Run ros2 launch rov_sim pilot_training.launch.xml --show-args for SITL/MAVProxy and parameter flags (use_map, use_console, instance, sysid, param_dir, param_file).

### Launch Examples

```bash
# Levels 1-4 (default mini scale, aggressive contoured terrain, coral reefs)
ros2 launch rov_sim pilot_training.launch.xml level:=1
ros2 launch rov_sim pilot_training.launch.xml level:=2
ros2 launch rov_sim pilot_training.launch.xml level:=3
ros2 launch rov_sim pilot_training.launch.xml level:=4

# Big world scale + Beer-Lambert RGB-D depth fog + headless Gazebo (fly via QGC)
ros2 launch rov_sim pilot_training.launch.xml level:=4 scale:=big depth_fog:=true gui_mode:=headless

# Big world scale using the locally cached Fuel OceanFloorShipwreck PBR mesh
ros2 launch rov_sim pilot_training.launch.xml level:=4 scale:=big ship_model:=fuel

# Beginner-friendly gentle terrain or classic flat seabed
ros2 launch rov_sim pilot_training.launch.xml level:=1 terrain_intensity:=gentle
ros2 launch rov_sim pilot_training.launch.xml level:=3 terrain:=flat

# Lower tether physics budget on modest hardware
ros2 launch rov_sim pilot_training.launch.xml level:=3 tether_links:=20

# Split terminals: Terminal 1 (Gazebo + HUD + grader), Terminal 2 (ArduSub SITL only)
ros2 launch rov_sim pilot_training.launch.xml level:=3 use_sitl:=false
ros2 launch rov_sim pilot_training.launch.xml level:=3 use_gz:=false
```

---

## Hardware Tuning, Troubleshooting & Tests

- **Hardware tuning:** Default L3/L4 with tether_links:=30 runs around 0.63× real-time headless on an 8-core laptop (Ryzen 7 PRO 6850U); pass tether_links:=20, gui_mode:=headless (fly via QGC), or terrain:=flat for higher RTF. Batched coral colonies have zero collision geometry and add zero DART physics overhead.
- **Troubleshooting:**
  - **Infinite sudo / apt-get update loop when sourcing /opt/ros/jazzy/setup.bash in zsh:** use source /opt/ros/jazzy/setup.zsh (and source install/setup.zsh) instead; in zsh, setup.bash falls back to sourcing ./setup.sh from the current directory.
  - **ModuleNotFoundError: No module named 'ament_package' during colcon build:** run source /opt/ros/jazzy/setup.bash (or setup.zsh in zsh) before colcon build (if a previous failed build left stale files, run rm -rf build install log first).
  - **gz sim exits 255:** prepend /usr/share/gz to GZ_CONFIG_PATH.
  - **Ardusupri submodule not initialized during CMake:** run git submodule update --init --recursive or pass -DBUILD_ARDUSUB_SITL=OFF if only building the Gazebo assets/nodes.
  - **ship_model:=fuel or terrain:=fuel cache-not-found error:** use default ship_model:=local or cache OceanFloorShipwreck under ~/.gz/fuel first.
  - **use_mavros:=true fails:** install rov_mavros in your workspace and run sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_dataset.sh.
- **Run reports:** JSON run logs and summary.csv are saved atomically to ~/.ros/pilot_training_runs/ (override with log_dir:=/path/to/dir).
- **Unit & integration tests:**

```bash
PYTHONPATH=. pytest test -v
```
