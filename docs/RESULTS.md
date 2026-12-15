# Go2 autonomous patrol planning: results

**Summary (read this first)**
1. From one recorded LiDAR walk (lower floor, stairs, upper floor, stairs, lower floor) the pipeline built its own 3-D map (KISS-ICP) and its own floor plans. Nothing is trained and no route is hand-coded.
2. In a 2-D simulation, frontier exploration mapped 99.8 % (lower floor), 99.9 % (upper floor) and 100 % (construction site) of the reachable area, starting from no map.
3. The robot then planned its own patrol on the map it had built. It saw 99.3 % / 98.4 % / 98.9 % of the true reachable area (lower / upper / site).
4. The saved map and base make the next visit faster: 3.1 min saved (lower floor), 2.0 min (upper floor), 7.0 min (site). Run-2 paths stay 100 % inside true free space.
5. On the real floors the own patrol is 3 to 4 times shorter than a lawnmower sweep (116 m vs 369 m, 113 m vs 425 m) with similar coverage. It is longer than the human walk (58 m / 50 m) but sees about 7 to 8 points more of the inspectable area.
6. The full two-floor route, both stairways included, is 177 m = 4.9 min at 0.6 m/s.
7. On the construction site a hand-coded 12-waypoint route sees 72 % of the reachable area; the robot's own route sees 99 % (162 m vs 221 m).
8. Stretch goals: change detection (stage 1 to stage 3) recovers a deliberate 0.4 / 0.3 m, 1.5 degree offset exactly and finds 70 % of the new-obstacle cells at 100 % precision. POI mode orders 5 named points in 115 m = 3.2 min = 2.7 % of a charge.
9. **Do NOT claim:** that this ran on the robot, in Gazebo, or in 3-D; the exploration is a 2-D simulation and the recording was human-driven. **Do NOT claim** a map accuracy: there is no ground truth, KISS-ICP has no loop closure, and the map drifts (limits in LIMITATIONS.md).
10. **Do NOT claim** the floor areas match the README's 431 / 336 m². Ours are 162 / 148 m² of connected free floor on the 0.10 m planning grid, a different and stricter definition. Stairs are a known connection, not something the planner climbed.

## Slide order

| # | File | What to say |
|---|---|---|
| 1 | `02_map_topview.png` | The map the robot built from LiDAR alone, one view per floor |
| 2 | `03_map_sideview_two_floors.png` | Two floors and the stairs; spacing is 3.99 m by plateau average and 3.34 / 3.17 m per flight, because of vertical drift |
| 3 | `05_floorplan_lower.png` | Floor plan for Nav2 (free floor 162 m² on the planning grid) |
| 4 | `07_patrol_lower.png` | The robot's own patrol: viewpoints, order, path |
| 5 | `09_compare_lower.png` | Own plan vs lawnmower vs human drive |
| 6 | `12_explore_construction_site.mp4` | Video: exploration from the gate with no prior map |
| 7 | `13_explore_construction_site_final.png` | What it learned and the patrol it planned |
| 8 | `21_handcoded_vs_own_route.png` | Hand-coded vs own route on the site |
| 9 | `15_explore_real_lower_floor_final.png` | The same code on the real lower floor |
| 10 | `11_multifloor_route.png` | Two-floor route with both stairways |
| 11 | `18_stretch_change_detection.png` | Change detection, stage 1 to stage 3 |
| 12 | `19_stretch_poi_route.png` | Points of interest, order and battery |
| 13 | `20_stretch_camera_snapshots.png` | Camera frames placed on the floor plan (contains camera images, may show people) |
| 14 | `04_trajectory_kissicp_vs_odom.png` | Backup: how far KISS-ICP and leg odometry disagree |

## Numbers

| Item | Value |
|---|---|
| Recording | 3036 scans, about 30 k points each, 303 s |
| Map | 3.2 M points (5 cm voxels); KISS-ICP path 125 m (123 m horizontal) vs leg odometry 102 m |
| Loop gap (start to end) | KISS-ICP 0.29 m horizontal (0.90 m incl. height); leg odometry 2.56 m |
| Stairs | up +3.34 m, down -3.17 m per flight; floor spacing 3.99 m by plateau average; README says 3.6 m. Two stairways found; README says one flight |
| Free floor (one definition everywhere: 0.10 m planning grid, connected) | lower 162 m², upper 148 m². The same floor counted on the 0.05 m grid before clean-up: 171 / 156 m² (labelled on figs 05 and 06) |
| Lower floor | 11 viewpoints, own patrol 116 m (3.2 min), 98.4 % of the inspectable area seen (97.2 % of all free floor) |
| Lower floor baselines | lawnmower 369 m (10.2 min) 99.3 %; human walk 58 m 91.0 % |
| Upper floor | 9 viewpoints, own patrol 113 m (3.1 min), 97.3 % of the inspectable area seen (88.5 % of all free floor) |
| Upper floor baselines | lawnmower 425 m 99.4 %; human walk 50 m 90.4 % |
| Two-floor route | 177 m = 4.9 min (lower 82.9 + stairs 8.6 + upper 67.2 + stairs 7.9 + return 10.1) |
| Sim: lower floor | explored 113 m, mapped 99.8 %, patrol 116 m / 11 viewpoints, 99.3 % seen; run 1 6.4 min, run 2 3.2 min, saved 3.1 min |
| Sim: upper floor | explored 71 m, mapped 99.9 %, patrol 97 m / 8 viewpoints, 98.4 % seen; run 1 4.7 min, run 2 2.7 min, saved 2.0 min |
| Sim: construction site | reachable 858 m², explored 252 m, mapped 100 %, patrol 221 m / 21 viewpoints, 98.9 % seen; run 1 13.2 min, run 2 6.2 min, saved 7.0 min |
| S1 change detection | detected 6.7 m² (6.2 new, 0.5 removed); observable true change 25.2 m² (21.4 new, 3.8 removed); recall of new 70 %, precision 100 %; 34 m² of change is not visible from outside; 45 m² of day-1 free space is blocked by scaffolding or unseen on day 2 |
| S2 POI tour | Generator, Cutting station, Column C2 (grid C2), Trench by steel plate, Debris pile, base: 115 m = 3.2 min = 2.7 % of a charge. The given order would be 169 m (+41 %), the worst 197 m. With only 84 m of budget: Column C2, Cutting station, Generator (74 m) |
| S4 hand-coded vs own (site) | hand-coded 162 m, 72.1 % seen; own 221 m, 98.9 % seen |

"Seen" means seen from a viewpoint within 6 m by ray casting. "Inspectable" cells are free cells visible from at least one standing position.

## What changed in this version (fixes)

- The POI "Column C2" is now the in-progress grid column C2 (`column_15`, centre about 32.5, 10.5), not a column of the finished building. All POI positions come from the metadata object they name.
- The site rasteriser keeps the two doorways of the in-progress walls free (ramp side on x = 20.5, y 12.8 to 15.6; south steps on y = 4.5, x 28.4 to 30.6). Exploration now enters the building. The earlier claim "253 m² of interior enclosed" was an artefact of the filled doorways and is withdrawn; the remaining 45 m² is the scaffolding band on the north and east sides.
- The earlier site numbers (explored 318 m, patrol 234 m, 22 viewpoints, 8.8 min saved) are superseded by the table above.

## Real vs simulated

**Real (from the recorded Go2 data):** the LiDAR scans, the KISS-ICP map and trajectory, the floor plans (Nav2 PGM/YAML), the stairs heights and lengths, the camera frames in figure 20, and the human-driven path used as a baseline.

**Computed on real data, not run on a robot:** the viewpoints, TSP tour and A* patrols (figures 07 to 11), planned offline on the real floor plans.

**Simulated:** all exploration videos (12, 14, 16). The robot is a point agent on a 2-D grid with a 10 m, 1 degree beam LiDAR model and 0.25 m steps. The lower- and upper-floor worlds use the real floor plans as ground truth for the simulator. The construction site is rasterised from the stage metadata of the Blender site; only the hand-coded-vs-own comparison reads the hand-coded waypoints. Figures 13, 18, 19 and 21 are simulated too.
