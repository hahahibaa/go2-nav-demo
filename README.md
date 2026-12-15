# Go2 Nav Demo: a quadruped that plans its own patrol at a site it has never seen

> **Question:** the simulated robot follows a patrol route someone hand-coded. What happens at a completely new site it has never seen?
>
> **Answer in this repo:** it builds its own map, explores the unknown space, works out its own patrol, and saves the map so the next visit starts from memory. **Nothing is trained.**

Built for a research internship on autonomous inspection with a **Unitree Go2 EDU** on construction sites (IIT Bombay-linked lab). The pipeline runs on a recorded Go2 LiDAR walk and on a simulated construction site.

![Exploration result on the construction site](docs/assets/site_final.png)

<video src="docs/assets/site_exploration.mp4" controls width="100%"></video>

*(If the video doesn't play inline, open `docs/assets/site_exploration.mp4`.)*

## Pipeline

```mermaid
flowchart LR
    A[Go2 LiDAR + IMU recording] --> B[C1 data check]
    B --> C[C2 KISS-ICP SLAM<br/>IMU-levelled, planar]
    C --> D[C3 floor plans<br/>Nav2 PGM + YAML]
    D --> E[C4 patrol planner<br/>view planning + set cover + TSP + A*]
    D --> F[C5 2-D exploration sim<br/>frontiers, memory]
    F --> E
    F --> G[(site memory<br/>map + base)]
    G -->|next visit| E
    E --> H[S1 change detection<br/>S2 POI mode<br/>S4 vs hand-coded]
```

| Stage | What it does | Script |
|---|---|---|
| C1 | Checks the recording (scan count, points per scan, NaNs, time stamps) | `c1_bag_report.py` |
| C2 | KISS-ICP odometry made planar and IMU-levelled, builds a 5 cm map | `c2_slam.py`, `planar_kiss.py` |
| C3 | Floor plans per floor, aligned to the walls, stairs marked, exported for Nav2 | `c3_floorplans.py` |
| C4 | Own patrol per floor: viewpoints every 0.5 m, 6 m ray-cast visibility, greedy set cover (95 % or more), TSP (nearest neighbour + 2-opt) on real walking distances, A* with path smoothing, compared with a lawnmower sweep and the human walk | `c4_patrol.py`, `planlib.py` |
| C5 | 2-D frontier exploration (10 m, 1° beams), patrol on the map it built, persistent site memory, run 2 loads it | `c5_explore_demo.py`, `explore.py` |
| S1 | Day-1 vs day-2 change detection (chamfer alignment) | `s1_change.py` |
| S2 | Visit 5 named points in the best order within a battery budget | `s2_poi.py` |
| S3 | Colour camera snapshots placed on the floor plan | `s3_camera.py` |
| S4 | Hand-coded route vs own route | `s4_handcoded.py` |

## Headline results

| | Lower floor | Upper floor | Construction site (sim) |
|---|---|---|---|
| Reachable area mapped by exploration | 99.8 % | 99.9 % | 100 % |
| Own patrol length / time | 116 m / 3.2 min | 113 m / 3.1 min | 234 m / 6.5 min |
| Area seen by own patrol | 99.3 % | 98.4 % | 98.8 % |
| Lawnmower sweep for comparison | 369 m | 425 m | n/a |
| Run 2 (from memory) saves | 3.1 min | 2.0 min | 8.8 min |

- The own patrol is about **3 to 4 times shorter than a lawnmower sweep** with similar coverage.
- A two-floor route with both stairways comes to **177 m, about 4.9 min** at 0.6 m/s.
- **Hand-coded vs own route, construction site:** 73 % seen vs 99 % seen.

<p align="center">
  <img src="docs/assets/handcoded_vs_own.png" width="48%">
  <img src="docs/assets/poi_route.png" width="48%">
</p>

![Change detection](docs/assets/change_detection.png)

Full table, real-vs-simulated split and what *not* to claim: [docs/RESULTS.md](docs/RESULTS.md). Known weaknesses: [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

## Honest scope

- Maps and floor plans are **real** (from the Go2 recording). Exploration is a **2-D simulation** on those maps and on a rasterised construction-site layout. Nothing ran on the robot or in Gazebo.
- KISS-ICP has no loop closure, so the map drifts. The drift is reported, not hidden.
- Stairs are a known connection in the route, not something the planner decided to climb.
- There is no ground truth for map accuracy.

## Data policy

The robot recordings belong to IIT Bombay. **They are not in this repo**, and neither are maps, point clouds, floor plans or camera frames made from them (all git-ignored). The figures here come from the simulated construction site only. To reproduce, put the recording in `~/data/civil` and run:

```bash
python -m venv venv && source venv/bin/activate
pip install -r requirements.txt
bash run_all.sh
```

Tested on WSL2 Ubuntu 22.04 with ROS 2 Humble and Python 3.10. The code only needs ROS 2 message definitions through `rosbags`.

## Repository layout

```
c1..c5 *.py     core pipeline          s1..s4 *.py   stretch goals
planlib.py      grids, raycast, set cover, TSP, A*     explore.py   exploration sim
site_world.py   construction-site rasteriser           planar_kiss.py   planar KISS-ICP
docs/           results, limitations, figures
```

## Other things I've built

This project sits alongside:

- **Construction-site simulation:** a procedural site in Blender (three construction stages), a Go2 model, and ROS 2 Humble + Gazebo Fortress. It provides the metadata this repo rasterises.
- **eYRC Niti-Vahan (Task 3):** an autonomous-vehicle task, tuned to a full 80/80 on the portal with a team of two.
- **Reinforcement-learning robot arm:** a 3-DOF arm trained with PPO in PyBullet, with reward shaping for a push task.
- **EEG focus/relax detector:** BioAmp EXG Pill + Arduino Uno, with beta/alpha ratio and per-session calibration.
- **Portfolio:** [hibaddie.co](https://hibaddie.co).
