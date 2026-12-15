# Limitations

- **2-D planning for a quadruped.** Planning uses a flat occupancy grid with a 0.30 m inflation. Step height (16 cm), slopes (40 degrees), overhangs and negative obstacles are not modelled. The trench is handled as an obstacle only because the rasteriser marks it.
- **Stairs are a known connection, not planned.** Stairs A (up) and B (down) were found from the recording's height profile. Their lengths (8.6 m, 7.9 m) are measured from the human walk. The planner never decided where or how to climb.
- **No ground truth.** There is no surveyed map or motion-capture track, so map accuracy is unknown. Only internal consistency is reported.
- **KISS-ICP is odometry, with no loop closure.** Visible drift:
  - Height plateaus drift about 0.3 m per corridor. After coming back down, the floor reads 0.85 m above the start floor. This is why the floor spacing reads 3.99 m by plateau average but 3.34 m and 3.17 m per flight (README: 3.6 m).
  - Horizontal scale disagrees with leg odometry by about 19 % (corridor 41.5 m vs 35 m). I could not resolve which is right. The start-to-end loop gap is small (0.29 m horizontal), which does not prove the map is right.
  - Plain KISS-ICP drifted about 8 m in height because the body pitches by up to 25 degrees and ICP slides along the floor. It needed IMU levelling and a yaw-only (planar) pose constraint.
- **Free area is not the README's "seen" area.** Ours is 162 m² (lower) and 148 m² (upper) on the 0.10 m planning grid (171 / 156 m² before grid clean-up), against 431 m² and 336 m² in the README. We count only free floor connected to the path, with ground evidence and rays of at most 6 m. The README counts a different quantity. They do not match, and I do not claim they do.
- **Ray-swept free space can leak** through glass or very thin obstacles, which LiDAR sees through or misses.
- **Floor count:** the README says one flight of stairs. The data show two stairways (A up at the east end, B down at the west end).
- **The simulator is a 2-D grid, not Gazebo.** There is no dynamics, no localisation error and no sensor noise beyond the beam model. A real run would need localisation on the saved map (Nav2 / AMCL or similar).
- **The site is rasterised from bounding boxes.** Thin or hollow objects (scaffolding) can be wrongly blocked or invisible. The two doorways in the in-progress walls are added by hand from the generator's door list.
- **No live robot yet.** Nothing was run on the Go2.
- **Own patrol is longer than the human walk** (116 m vs 58 m on the lower floor) because it targets about 98 % coverage with 6 m visibility. The human walk covers about 91 %.
- **Change detection** (S1) only sees what is visible from outside. 34 m² of true change is not observable, and it found 70 % of the new-obstacle cells.
- **Software versions:** the pipeline ran on ROS 2 Humble and Python (KISS-ICP 2.2.6). The Go2 setup may use Jazzy, so message and package versions could differ.
- **Privacy:** camera frames (figure 20) show building interiors and may contain people. The robot data belongs to IIT Bombay, stays local in `~/data/civil`, and is not in the GitHub repo.
