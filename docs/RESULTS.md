# Go2 autonomous patrol planning: results

**Summary (read this first)**
1. From one recorded LiDAR walk (lower floor, stairs, upper floor, stairs, lower floor), the pipeline built its own 3-D map (KISS-ICP) and its own floor plans. Nothing is trained and no route was hand-coded.
2. On the floor plans and on a construction-site layout, a 2-D simulated robot explored unknown space with frontier exploration and mapped 99.8 % / 99.9 % / 100 % of the reachable area (lower floor / upper floor / site).
3. It then planned its own patrol on the map it had built (view planning, greedy set cover, TSP, A*): 98–99 % of the true reachable area is seen (lower 99.3 %, upper 98.4 %, site 98.8 %).
4. Saved map + base location make the next visit faster: 3.1 min saved (lower floor), 2.0 min (upper floor), 8.8 min (site). Run-2 paths stay 100 % inside true free space.
5. Own patrol vs lawnmower sweep: about 3× to 4× shorter (lower 116 m vs 369 m, upper 113 m vs 425 m) with similar coverage. It is longer than the human-driven walk (58 m / 50 m) but sees about 8 points more of the inspectable area (98 % vs 91 %).
6. Full two-floor route including both stairways: 177 m = 4.9 min at 0.6 m/s.
7. Stretch: change detection recovers a deliberate 0.4/0.3 m, 1.5° start offset exactly and finds 64 % of new-obstacle cells at 100 % precision. POI mode orders 5 named points: 122 m, 3.4 min, 2.8 % of a charge. Hand-coded route vs own route on the site: 73 % vs 99 % seen.
8. **Do NOT claim:** that this ran on the robot, in Gazebo, or in 3-D. The exploration is a 2-D simulation. The robot was driven by a human in the recording.
9. **Do NOT claim:** that the map is accurate to a ground truth (there is none), or that the floor areas match the README's "431 / 336 m²". Ours are about 160 / 150 m² of connected free floor, which uses a different and stricter definition.
10. **Do NOT claim:** that SLAM is loop-closed. KISS-ICP is odometry. Visible drift is reported in LIMITATIONS.md. Stairs are a known connection, not something the planner traversed.

## Numbers

| Item | Value |
|---|---|
| Recording | 3036 scans, about 30 k points each, 303 s |
| Map | 3.2 M points (5 cm voxels); KISS-ICP path 125 m (123 m horizontal) vs leg odometry 102 m |
| Loop gap (start to end) | KISS-ICP 0.29 m horizontal (0.90 m incl. height); leg odometry 2.56 m |
| Stairs | up +3.34 m, down −3.17 m (README says 3.6 m); two stairways found, README says one flight |
| Lower floor | free area 162 m², 11 viewpoints, own patrol 116 m (3.2 min), 98.4 % of inspectable cells seen |
| Lower floor baselines | lawnmower 369 m (10.2 min) 99.3 %; human walk 58 m 91 % |
| Upper floor | free area 148 m², 9 viewpoints, own patrol 113 m (3.1 min), 97.3 % seen |
| Upper floor baselines | lawnmower 425 m 99.4 %; human walk 50 m 90.4 % |
| Two-floor route | 177 m = 4.9 min (lower 82.9 + stairs 8.6 + upper 67.2 + stairs 7.9 + return 10.1) |
| Sim: lower floor | explored 113 m, mapped 99.8 %, patrol 116 m / 11 viewpoints, 99.3 % seen; run 1 6.4 min, run 2 3.2 min, saved 3.1 min |
| Sim: upper floor | explored 71 m, mapped 99.9 %, patrol 97 m / 8 viewpoints, 98.4 % seen; run 1 4.7 min, run 2 2.7 min, saved 2.0 min |
| Sim: construction site | reachable 856 m², explored 318 m, mapped 100 %, patrol 234 m / 22 viewpoints, 98.8 % seen; run 1 15.3 min, run 2 6.5 min, saved 8.8 min |
| S1 change detection | detected 2.4 m² (new), observable true change 11.0 m², recall 64 %, precision 100 %, 253 m² of day-1 interior now enclosed and unobservable |
| S2 POI tour | Column C2, Debris pile, Trench, Cutting station, Generator, base: 122 m = 3.4 min = 2.8 % of a charge. The given order would be 163 m (+30 %). |
| S4 hand-coded vs own (site) | hand-coded 211 m, 73.2 % seen; own 234 m, 98.8 % seen |

"Seen" means seen from a viewpoint within 6 m by ray casting. The inspectable cells are free cells visible from at least one navigable position.

## Real vs simulated

**Real (from the recorded Go2 data):** the LiDAR scans, the KISS-ICP map and trajectory, the floor plans (Nav2 PGM/YAML in `nav2_maps/`), the stairs heights and lengths, the camera frames in figure 20, and the human-driven path used as a baseline.

**Computed on real data, not run on a robot:** the viewpoints, TSP tour and A* patrols (figures 07–11). They are planned offline on the real floor plans.

**Simulated:** all exploration videos (12, 14, 16). The robot is a point agent in a 2-D grid with a 10 m, 1° beam LiDAR model and 0.25 m steps. The lower- and upper-floor worlds are the real floor plans used as ground truth for the simulator. The construction site is rasterised from the stage metadata, and only that route comparison reads the hand-coded waypoints. Figures 18, 19 and 21 are simulated too.
