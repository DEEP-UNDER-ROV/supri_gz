# SUPRI Gazebo Simulation and Pilot Training

Gazebo Harmonic (gz-sim8) and ArduSub SITL simulation package (rov_sim) for the SUPRI ROV, featuring a 4-level underwater pilot-training course with QGroundControl H.264 FPV streaming, automated grading, physical tether physics, and ocean current disturbances.

Level 4 big arena with aggressive Fuel terrain and PBR shipwreck (`level:=4 scale:=big ship_model:=fuel`):

![Pilot Training World Level 4 Fuel](docs/images/pilot_training_world.jpg)

ROV with spotlight beams and physical tether:

![udin_rov_pilot ROV close-up](docs/images/pilot_training_rov.jpg)

## Repository Layout

This repository is structured as a single ROS 2 package (rov_sim) at the root to keep clones small:

- thirdparty/Ardusupri is the only git submodule (SUPRI ArduSub SITL on the `pid_att` branch), with `thirdparty/COLCON_IGNORE` so colcon skips internal ArduPilot ROS tools.
- plugins/ardupilot_plugin vendors ArduPilotPlugin directly (~116 KB C++), avoiding the 83 MB ardupilot_gazebo submodule.
- models/training contains compact procedural boulders, coral colonies, arch, marker, clump weight, and a lightweight trawler mesh under 1 MB total.
- Optional Fuel PBR shipwreck and terrain models are cached outside git under `~/.cache/rov_sim` when `ship_model:=fuel` is used.

## Training Levels

By default, every level launches with `scale:=mini`, `ship_model:=local`, `terrain:=contour`, and `terrain_intensity:=aggressive`, populated with fractured basalt/moss rock clusters and visual-only coral colonies (staghorn, table, and brain coral).

Scale presets:
- mini (default): compact arena with a 10 m wreck, 30-32 m tether, and uniform tether link lengths.
- big: expanded arena with an 18 m (1.8x) wreck, 45-55 m tether, and graded tether links from 2.4 m at the anchor to 0.9 m at the ROV.

### Level 1 - Rocks and Cable Corridor

- Mission: follow the subsea cable corridor through 4 rock gates
- Defaults: clear visibility, 0.0 m/s current, tether off, sediment plume off
- Par / max time: 120 / 240 s (mini), 150 / 300 s (big)

![Level 1 default world](docs/images/level1_default.jpg)

### Level 2 - Wreck Perimeter Inspection

- Mission: 360-degree perimeter orbit around the sunken wreck
- Defaults: murky visibility, 0.20 m/s current at 90 deg, tether off, sediment plume on
- Par / max time: 150 / 300 s (mini), 180 / 360 s (big)

![Level 2 default world](docs/images/level2_default.jpg)

### Level 3 - Reef-Ringed Wreck and Tether

- Mission: orbit the reef-ringed wreck and unwind tether turns to at most 0.6 net turns
- Defaults: murky visibility, 0.25 m/s current at 90 deg, tether on, sediment plume on
- Par / max time: 180 / 360 s (mini), 220 / 420 s (big)

![Level 3 default world](docs/images/level3_default.jpg)

### Level 4 - End-to-End Mission

- Mission: navigate the rocks and cable corridor, orbit the wreck, unwind tether, and return inside x <= 1.5 m
- Defaults: heavy visibility, 0.35 m/s current at 90 deg with gusts, tether on, sediment plume on
- Par / max time: 240 / 450 s (mini), 300 / 540 s (big)

![Level 4 default world](docs/images/level4_default.jpg)

## Quick Start and Installation

Tested on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic.

### 1. Clone

Standalone directory:

```bash
git clone --recursive https://github.com/DEEP-UNDER-ROV/supri_gz.git ~/supri_gz
cd ~/supri_gz
```

Or inside an existing ROS 2 workspace (for MAVROS or control/perception integration):

```bash
git clone --recursive https://github.com/DEEP-UNDER-ROV/supri_gz.git ~/ros2_ws/src/supri_gz
cd ~/ros2_ws
```

### 2. Install Dependencies

Run `./setup.sh` from the repository root, or install packages manually:

```bash
sudo apt-get update
sudo apt-get install -y \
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

On a fresh machine, also run the ArduSub SITL prerequisite installer once:

```bash
cd thirdparty/Ardusupri
./Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
cd ../..
```

### 3. Build

The first build (`BUILD_ARDUSUB_SITL=ON` by default) builds both ArduSub SITL via waf and the rov_sim plugins and nodes:

```bash
# Standalone inside ~/supri_gz
colcon build --base-paths .
source install/setup.bash

# Or inside ~/ros2_ws
colcon build --packages-up-to rov_sim
source install/setup.bash
```

For fast rebuilds once ArduSub SITL is already built:

```bash
colcon build --base-paths . --cmake-args -DBUILD_ARDUSUB_SITL=OFF
```

If ros-jazzy-ros-gz-bridge overrides `GZ_CONFIG_PATH` and causes `gz sim` to exit with code 255, prepend `/usr/share/gz`:

```bash
export GZ_CONFIG_PATH="/usr/share/gz:${GZ_CONFIG_PATH:-}"
```

### 4. Launch

4-level pilot training simulator:

```bash
ros2 launch rov_sim pilot_training.launch.xml level:=1
```

Standard udin_rov simulation (Gazebo + SITL without the training arena):

```bash
ros2 launch rov_sim rov_sim.launch.xml
```

## QGroundControl Setup

- Video stream: in Application Settings -> Video, choose UDP h.264 Video Stream on UDP port 5600 (`qgc_video_port`). The 640x360 20 Hz feed uses software x264enc and includes the HUD overlay (`hud_overlay:=true`).
- MAVLink: with `use_mavros:=false` (default), QGC connects directly to ArduSub SITL on UDP port 14550 and receives grader STATUSTEXT messages there. With `use_mavros:=true` (requires `rov_mavros` in your workspace), MAVROS owns port 14550 and forwards GCS traffic to UDP port 19555 (`qgc_mavlink_port` resolves to 19555 automatically).

## Terrain, Coral Reefs, and Optional Fuel Models

- `ship_model:=local|fuel`: `local` (default) uses a lightweight offline trawler mesh; `fuel` extracts a PCA-aligned PBR hull once into `~/.cache/rov_sim/fuel_sunken_ship_v1.obj` from a locally cached OpenRobotics OceanFloorShipwreck model under `~/.gz/fuel` while keeping deterministic box colliders.
- `terrain:=auto|contour|fuel|flat`: `auto` (default) chooses `fuel` when `ship_model:=fuel` and `contour` otherwise. `contour` generates corridor hills, around-ship ridges, and 6.5-18 m surrounding mountains; `fuel` crops and caches Ground and Rock meshes (`~/.cache/rov_sim/fuel_terrain_v1_ground.obj` and `fuel_terrain_v1_rock.obj`) from the local OceanFloorShipwreck cache; `flat` uses a flat seabed plane. Rocks, cable waypoints, markers, and corals drape onto whichever terrain is active.
- `terrain_intensity:=auto|gentle|aggressive`: applies to both `contour` and `fuel` modes (`auto` resolves to `aggressive`). Controls corridor hill height, flat wreck pad tightness, and orbit-band ridges; use `terrain_intensity:=gentle` for flatter terrain with the same mesh resolution and RTF.
- Coral colonies and rock clusters: each level scatters fractured basalt/moss rock clusters across the valley and around the wreck, paired with batched visual-only coral colonies inside a single static model (`coral_reef_flora`) for zero collision overhead.

### How to Get the Optional Fuel Model

`ship_model:=fuel` and `terrain:=fuel` read OpenRobotics OceanFloorShipwreck from your local Gazebo Fuel cache (`~/.gz/fuel`) without runtime network downloads and without adding large assets to git.

1. Download the model once to your local Fuel cache:

```bash
gz fuel download -v 4 -u https://fuel.gazebosim.org/1.0/OpenRobotics/models/OceanFloorShipwreck
```

Alternatively, launching `ros2 launch rov_sim rov_sim.launch.xml world:=shipwreck` once while online also downloads it into `~/.gz/fuel`.

2. Verify the cached Collada mesh exists:

```bash
ls ~/.gz/fuel/*/openrobotics/models/oceanfloorshipwreck/*/meshes/underwaterworld.dae
```

3. Run with `ship_model:=fuel`: on the first launch, `generate_training_world.py` extracts PCA-aligned OBJ meshes once into `~/.cache/rov_sim/` (`fuel_sunken_ship_v1.obj`, `fuel_terrain_v1_ground.obj`, `fuel_terrain_v1_rock.obj`), and later launches run offline. You can override the cache locations with `GZ_FUEL_CACHE_PATH` (default `~/.gz/fuel`) and `XDG_CACHE_HOME` (default `~/.cache`).

## Automated Grading and HUD

- State machine transitions from READY to ACTIVE to PASSED or FAILED (or FREE when `grading:=false`).
- Scoring starts at 100 (grades A >= 90, B >= 75, C >= 60, FAIL < 60 or hard fail):
  - Collisions have a 1.5 s debounce and cost 10 pts per hit (seabed, ship, rock, obstacle), with a hard fail after 5 hits (on the 6th hit).
  - Overtime costs 0.25 pt/s past par_time_s (capped at -20 pts), with a hard fail past max_time_s.
  - Cable and gates (Levels 1 and 4) track sequential gate clearance plus cable RMS error beyond a 0.8 m free band (-5 pt/m, capped at -15 pts).
  - Wreck inspection (Levels 2-4) tracks an 8-sector hull-OBB orbit within a 1.5-6.0 m standoff.
  - Tether (Levels 3-4) requires unwinding to at most 0.6 net turns (-10 pts if exceeded), with a snag stall warning at 8 s and hard fail at 20 s.
  - Return-to-start (Level 4) requires returning inside x <= 1.5 m.
- Burned-in HUD (`hud_overlay:=true`), MAVLink STATUSTEXT alerts (compid 191), and atomic JSON + `summary.csv` logs under `~/.ros/pilot_training_runs/` provide run feedback.

## Key Launch Arguments

- `level`: `1` (default), `2`, `3`, `4`
- `scale`: `mini` (default), `big`
- `visibility`: `clear`, `murky`, `heavy` (empty inherits level preset)
- `current_speed`, `current_dir`, `current_gust`: water current speed in m/s, XY heading in deg (default 90.0), and `true`/`false` +/-15% gusts
- `use_tether`, `tether_links`, `tether_mode`: enable tether chain, physics link count (default 30, clamped 8-60), and `uniform` or `graded` distribution
- `tether_length`, `tether_seg_len`: override total tether length or fixed segment length in meters
- `depth_fog`, `hud_overlay`: opt-in Beer-Lambert RGB-D spectral fog (default `false`) and OpenCV HUD overlay (default `true`)
- `sediment_plume`, `sediment_mode`: `auto` (default), `true`, `false`; mode `hybrid` (default), `3d`, `2d`
- `grading`: automated scoring and run logging (default `true`)
- `gui_mode`: `fpv_chase` (default), `chase`, `headless`
- `ship_model`: `local` (default offline mesh) or `fuel` (cached OceanFloorShipwreck PBR mesh)
- `terrain`, `terrain_intensity`: `auto` (default), `contour`, `fuel`, `flat`; relief `auto` (`aggressive`), `gentle`, `aggressive`
- `use_gz`, `use_sitl`, `use_mavros`: split Gazebo and SITL terminals (both default `true`), or enable MAVROS (default `false`)
- `qgc_video_port`, `qgc_mavlink_port`: UDP video port (default 5600) and MAVLink port (`auto` -> 14550 direct or 19555 with MAVROS)
- `log_dir`: output folder for JSON and CSV logs (defaults to `~/.ros/pilot_training_runs`)

Run `ros2 launch rov_sim pilot_training.launch.xml --show-args` to inspect SITL/MAVProxy and parameter flags (`use_map`, `use_console`, `instance`, `sysid`, `param_dir`, `param_file`).

### Launch Examples

```bash
# Default mini scale levels 1-4 (aggressive contoured terrain and coral reefs)
ros2 launch rov_sim pilot_training.launch.xml level:=1
ros2 launch rov_sim pilot_training.launch.xml level:=2
ros2 launch rov_sim pilot_training.launch.xml level:=3
ros2 launch rov_sim pilot_training.launch.xml level:=4

# Big world scale with Beer-Lambert depth fog and headless Gazebo (fly via QGC)
ros2 launch rov_sim pilot_training.launch.xml level:=4 scale:=big depth_fog:=true gui_mode:=headless

# Big world scale using the locally cached Fuel OceanFloorShipwreck PBR mesh
ros2 launch rov_sim pilot_training.launch.xml level:=4 scale:=big ship_model:=fuel

# Beginner gentle terrain or classic flat seabed
ros2 launch rov_sim pilot_training.launch.xml level:=1 terrain_intensity:=gentle
ros2 launch rov_sim pilot_training.launch.xml level:=3 terrain:=flat

# Lower tether link budget on modest hardware
ros2 launch rov_sim pilot_training.launch.xml level:=3 tether_links:=20

# Split terminals: Terminal 1 (Gazebo + HUD + grader), Terminal 2 (ArduSub SITL)
ros2 launch rov_sim pilot_training.launch.xml level:=3 use_sitl:=false
ros2 launch rov_sim pilot_training.launch.xml level:=3 use_gz:=false
```

## Hardware Tuning, Troubleshooting, and Tests

- Hardware tuning: default Level 3 and Level 4 with `tether_links:=30` run around 0.63x real-time headless on an 8-core laptop (Ryzen 7 PRO 6850U). Pass `tether_links:=20`, `gui_mode:=headless`, or `terrain:=flat` to increase RTF. Visual-only coral colonies add zero DART collision cost.
- `gz sim` exits 255: prepend `/usr/share/gz` to `GZ_CONFIG_PATH`.
- Ardusupri submodule not initialized during CMake: run `git submodule update --init --recursive` or pass `-DBUILD_ARDUSUB_SITL=OFF` to build only the Gazebo nodes and assets.
- `ship_model:=fuel` or `terrain:=fuel` cache-not-found error: use default `ship_model:=local` or download OceanFloorShipwreck first (see above).
- `use_mavros:=true` fails: install `rov_mavros` in your workspace and run `sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_dataset.sh`.
- Unit and integration tests:

```bash
PYTHONPATH=. pytest test -v
```
