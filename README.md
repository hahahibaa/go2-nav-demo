# Go2 Nav Demo: a quadruped that plans its own patrol at a site it has never seen

A research project in Prof. Varun Reja's lab at IIT Bombay (remote internship). It uses a Unitree Go2 EDU quadruped for construction-site inspection.

> **Data notice.** The real-robot recording used here belongs to IIT Bombay. It is **not** in this repo, and neither are point clouds, saved real-floor maps, camera frames or videos of the real floors. Ask the lab for access. Everything else (code, simulation, docs, plain result figures) is here.

![Own patrol planned on the robot's own map of the construction site](docs/figures/13_explore_site_final.png)

## 1. Goal

A Go2 EDU enters a construction site it has never seen. It maps the site with its own sensors, plans its own patrol, and remembers the site for the next visit.

- No hand-coded routes.
- Nothing is trained per site.

## 2. Step 1: my simulation setup

I built a procedural construction site in Blender (`sim/generate_site.py`). It is 40 m × 30 m and has three zones: a completed building, an in-progress building, and an outside reference area. It comes in three build stages. The scene has per-surface friction, collision proxies and a `site_metadata_stage*.json` file that describes every object, its class and its bounding box.

| Stage 1 to 3 | Aerial view, stage 2 |
|---|---|
| ![build stages](docs/figures/sim_build_stages.jpg) | ![aerial](docs/figures/sim_aerial_stage2.jpg) |

- **Gazebo:** the site is exported to an SDF world (`sim/construction_site.sdf`, made by `sim/export_site.py`). It loads in Gazebo Fortress (headless-tested, in WSL2 with ROS 2 Humble).
- **RViz2:** `sim/ros/view_site.launch.py` shows the site with the Go2. The Go2 URDF is converted from the MuJoCo Menagerie MJCF (`sim/ros/mjcf_to_urdf.py`) and published by `robot_state_publisher`.

![RViz2 overview](docs/figures/rviz_overview.jpg)

The first version of this setup had a **hand-coded patrol route**: twelve waypoints written by hand into the metadata. The professor's question was: *"your sim robot follows a patrol route you hand-coded. What happens at a completely new site it has never seen?"* This repo is my answer.

## 3. Step 2: the real robot data

The lab recorded a real Go2 walk in the Civil Department building: two floors, corridors and stairs, about 5 minutes. It is a ROS 2 bag (MCAP) with:

- a Hesai XT16 LiDAR,
- depth and colour cameras,
- the body IMU,
- leg odometry.

It is read with the `rosbags` Python package, with no ROS install and no custom messages (`common.py`, `c1_bag_report.py`).

Practical issues handled:

- **LiDAR clock offset.** The per-point timestamps run on the LiDAR's own clock, a large constant offset away from the robot clock. The dataset README gives the offset (`LIDAR_CLOCK_OFFSET` in `common.py`). `c1_bag_report.py` checks the result: after the correction the header stamp and the point stamps agree to within about 1 to 11 ms.
- **No `imu_link` frame.** The IMU orientation is used directly, and the LiDAR mounting rotation (base_link to `hesai_lidar`, from the calibration files) is applied by hand to level each scan (`c2_slam.py`).
- **An `odom` TF already exists** (leg odometry). It is used only as a comparison (figure 04), never as input to the map.

**The recording is IIT Bombay's and is not in this repo.** Put it in `~/data/civil/bag` once the lab grants access.

## 4. Step 3: learning how the robot navigates corridors, from real data

```mermaid
flowchart LR
    A[LiDAR + IMU recording] --> B[KISS-ICP SLAM<br/>IMU-levelled, planar]
    B --> C[3-D map]
    C --> D[Per-floor 2-D floor plans<br/>Nav2 PGM + YAML]
    D --> E[Own patrol<br/>viewpoints, TSP, A*]
    D --> F[2-D exploration simulator<br/>real floor plan = unknown world]
    F --> G[(saved memory)]
    G -->|next visit| E
```

1. **SLAM.** LiDAR-only KISS-ICP (`c2_slam.py`). Plain KISS-ICP drifted about 8 m in height because the body pitches. Levelling each scan with the IMU and constraining the pose to the plane (`planar_kiss.py`) fixed that.
2. **Floor plans.** The map is rotated to line up with the walls and split by floor using the robot's height. Each floor gets a 2-D plan in Nav2 format, and the stairs are marked (`c3_floorplans.py`).
3. **The robot's own patrol** (`c4_patrol.py`, `planlib.py`): viewpoints are chosen greedily until at least 95 % of the floor can be seen. They are ordered with a travelling-salesman tour on walking distances, and the paths come from A* with smoothing.
4. **Comparison** with a lawnmower sweep and with the human-driven path, then a **two-floor route** through the stairs.
5. **Exploration** (`c5_explore_demo.py`, `explore.py`): a 2-D simulator uses the real floor plan as an unknown world. The robot starts knowing nothing, explores frontier by frontier, maps everything, plans its patrol on its own map and saves its memory. On the next visit it loads the memory and skips exploration.

| Floor plan (lower) | Own patrol (lower) |
|---|---|
| ![floor plan](docs/figures/05_floorplan_lower.png) | ![patrol](docs/figures/07_patrol_lower.png) |

![own vs lawnmower vs human](docs/figures/09_compare_lower.png)

![two-floor route](docs/figures/11_multifloor_route.png)

Key numbers (real floor plans, 0.6 m/s):

| | Lower floor | Upper floor |
|---|---|---|
| Free floor (0.10 m planning grid) | 162 m² | 148 m² |
| Own patrol | 116 m, 3.2 min, 11 viewpoints | 113 m, 3.1 min, 9 viewpoints |
| Seen by own patrol (of inspectable area) | 98.4 % | 97.3 % |
| Lawnmower sweep | 369 m, 99.3 % | 425 m, 99.4 % |
| Human-driven recording | 58 m, 91.0 % | 50 m, 90.4 % |
| Exploration sim: mapped / explored | 99.8 % / 113 m | 99.9 % / 71 m |
| Patrol seen of true reachable area | 99.3 % | 98.4 % |
| Run 2 from memory saves | 3.1 min | 2.0 min |

The two-floor route including both stairways is **177 m, about 4.9 min**.

## 5. Step 4: applying it to my construction site

The same code and parameters, unchanged, on the Blender site. The world is rasterised from `site_metadata_stage2.json` (object bounding boxes and traversability labels, with the doorways of the in-progress walls kept open). The hand-coded waypoints are not read, except for the final comparison figure.

Video of the exploration: [docs/media/site_exploration.mp4](docs/media/site_exploration.mp4)

- **Exploration** from the gate with no prior map, then the own patrol on the built map, then memory for the next visit.
- **Hand-coded vs own route.**
- **Change detection** between build stages (stage 1 to stage 3).
- **POI mode:** best visiting order for named points, with return to base under a battery budget.

| Hand-coded vs own route | POI mode |
|---|---|
| ![hand-coded vs own](docs/figures/21_handcoded_vs_own.png) | ![poi](docs/figures/19_poi_route.png) |

![change detection](docs/figures/18_change_detection.png)

| Construction site (simulation) | |
|---|---|
| Reachable area | 858 m² |
| Exploration | 252 m, 7.0 min, 100 % of reachable area mapped |
| Own patrol | 221 m, 6.2 min, 21 viewpoints, 98.9 % seen |
| Run 1 vs run 2 (from memory) | 13.2 min vs 6.2 min, saves 7.0 min |
| Hand-coded route vs own route | 162 m, 72.1 % seen vs 221 m, 98.9 % seen |
| Change detection, stage 1 to 3 | detected 6.7 m²; observable change 25.2 m²; recall of new obstacles 70 %, precision 100 %; recovered a deliberate 0.4 / 0.3 m, 1.5 degree start offset exactly |
| POI tour (5 points, return to base) | Generator, Cutting station, Column C2, Trench by steel plate, Debris pile: 115 m, 3.2 min, 2.7 % of a charge; the given order would be 169 m (+41 %). With only 84 m of budget: Column C2, Cutting station, Generator |

Change detection is limited by what is visible from outside: 34 m² of true change cannot be seen, and 45 m² of day-1 free space is blocked by new scaffolding or unseen on day 2.

## 6. Visualisation

- **Site view:** RViz2 (step 1), see `sim/ros/` and the RViz figure above.
- **Results:** the figures in `docs/figures/` and the exploration video `docs/media/site_exploration.mp4`.
- Figures and videos of the real floors, and the camera-snapshot figure, exist only in the local results folder.

![RViz2 close-up](docs/figures/rviz_closeup.jpg)

## 7. Real vs simulated

**Real, from the robot recording:**
- LiDAR scans, the KISS-ICP map and trajectory, the floor plans, the stairs heights, the camera frames, and the human-driven path.

**Computed offline on that real data:**
- The viewpoints, TSP tours, A* paths and the two-floor route.

**Simulated:**
- All exploration runs. They are a 2-D grid simulator (10 m, 1 degree beam LiDAR, 0.25 m steps). It is not Gazebo, and it is not on the robot.
- The construction-site results, which come from my own Blender site.
- The recording itself was human-driven.

## 8. Limitations and next steps

Short version of [docs/LIMITATIONS.md](docs/LIMITATIONS.md):

- KISS-ICP is odometry with no loop closure. Height drifts by about 0.3 m per corridor, and the floor reads 0.85 m high after the return. Horizontal scale differs from leg odometry by about 19 %.
- There is no ground truth, so map accuracy is unknown.
- Planning is 2-D, which is a simplification for a legged robot (16 cm step limit, slopes).
- Stairs are a known link, not something the planner chose to climb.
- The free area (162 / 148 m²) uses a stricter definition than the README area of the recording (431 / 336 m²).

Next steps:

1. Loop-closed SLAM (RTAB-Map or FAST-LIO).
2. Live frontier exploration on the Go2, with Nav2 sending velocity commands to Unitree's controller.
3. Terrain- and stairs-aware planning that respects the 16 cm step limit.
4. Wet-ground and slip detection.
5. A vision-language model layer to recognise site activities.

## 9. How to run

Requirements: Linux or WSL2 (tested on Ubuntu 22.04), Python 3.10, `ffmpeg`. ROS 2 is not needed to run the pipeline.

```bash
git clone <this repo> && cd go2-nav-demo
python3 -m venv venv && source venv/bin/activate
pip install -r requirements.txt
# real-data part: put the bag in ~/data/civil/bag (and calibration/) once the lab grants access
./run_all.sh            # full pipeline; use --skip-slam to reuse an existing map
```

Without the recording, the construction-site parts still run on their own: `python c5_explore_demo.py construction_site`, then `s1_change.py`, `s2_poi.py` and `s4_handcoded.py`.

| Script | What it does |
|---|---|
| `c1_bag_report.py` | Checks the recording and writes `out/bag_report.txt` |
| `c2_slam.py`, `planar_kiss.py` | IMU-levelled, planar KISS-ICP and the 5 cm map |
| `c3_floorplans.py` | Per-floor plans (PGM, YAML, PNG), stairs marked |
| `c2_figs.py` | Map and trajectory figures |
| `c4_patrol.py` | Viewpoints, TSP, A*, lawnmower and human baselines, two-floor route |
| `c5_explore_demo.py`, `explore.py` | Frontier exploration, memory, videos |
| `s1_change.py` | Change detection between build stages |
| `s2_poi.py` | Points of interest with a battery budget |
| `s3_camera.py` | Camera snapshots on the floor plan (needs the recording) |
| `s4_handcoded.py` | Hand-coded vs own route |
| `collect.py` | Copies numbered results to `$RESULTS_DIR` (default `results/`, git-ignored) |
| `planlib.py`, `site_world.py`, `viz.py`, `common.py` | Shared libraries |

Outputs go to `out/` (git-ignored): figures in `out/figs/`, videos in `out/videos/`, saved site memory in `out/site_memory/<site>/`, metrics in `out/metrics_*.json`.

The `sim/` folder has the Blender site generator, the exporters and the ROS 2 viewer. Textures are not included; run `sim/scripts/fetch_textures.py` to download them. Blender 5.x and ROS 2 Humble are needed only for that part (see [sim/README.md](sim/README.md)).

## 10. Credits and licences

- Go2 model: MuJoCo Menagerie (BSD-3-Clause).
- Textures: Poly Haven (CC0). Not redistributed here.
- KISS-ICP: MIT licence.
- Data: IIT Bombay. Not redistributed.
- Code, simulation and documents in this repo: my own work.
