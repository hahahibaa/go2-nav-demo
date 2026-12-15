# Status and next steps

## Done (session 1, 4 Dec 2026)
- `generate_site.py` builds the site procedurally at real scale in metres: 3 zones plus a yard, about 140 objects with semantic names, one collection per zone, PBR materials (CC0 Poly Haven textures plus an HDRI), and stages 1, 2 and 3.
- Physics and environment metadata are on every object as custom properties and in `site_metadata.json`: surface mu and traversability, static/movable with mass, a collision proxy per object, 11 emitters, 12 patrol waypoints, and the robot pose.
- The Go2 is assembled from the MuJoCo Menagerie MJCF (body tree plus `home` keyframe), with its feet on the ground at `wp_01` facing into the site.
- Renders: aerial, robot's-eye, dusty day, night with floodlights, and the top-down overlay diagram. Aerial and dusty shots also exist for stages 1 and 3.
- RViz2 view (ROS 2 Humble): coloured site meshes, zones, the waypoint route, plume domes, and the Go2 URDF (converted from the MJCF) via robot_state_publisher at wp_01. Screenshots are `renders/rviz_overview.png` and `renders/rviz_closeup.png`.
- Exports: GLB and OBJ for the visual site and the collision proxies. `construction_site.sdf` loads in Gazebo Fortress (headless, 500 steps, no errors).

## Placeholder / known limitations
- **Geometry:** machines, workers and the cabin are blocky low-poly stand-ins. Workers are static figures; their metadata flags them `dynamic_agent: true` for later.
- **Friction:** mu values are starting estimates, not measured. In Gazebo each value combines with the Go2 foot mu (MJCF foot friction is 0.8), so tune them against real slip data.
- **Environment model:** emitters are illustrative numbers, nothing is physically simulated, and wind and plume advection are not modelled. The O2 dip in the trench is a confined-space placeholder.
- **SDF movables:** every model in the SDF is static. Movable items (cones, barriers, cement bags, pallets, the steel plate) have masses in the metadata but are not yet separate dynamic models.
- **SDF visuals:** the SDF visual uses one merged OBJ, which is fine for Fortress. On Harmonic you can switch it to `site_visual.glb`. The Gazebo GUI does not render under this WSL setup, so only the headless server load is tested (it runs 1000 steps cleanly). Use the RViz2 view (`ros/view_site.launch.py`) to look at the site from ROS.
- **Dust:** the volumetric dust appears only in the Blender renders. It is not in Gazebo.

## Next session (Humble + Fortress is what's installed, in WSL2 Ubuntu 22.04)
1. **Spawn the Go2 in Gazebo.** On Humble, use `go2_robot` (Unitree/legged-control based) or CHAMP with the Go2 config. The `unitree_go2_ros2` / CHAMP-on-Jazzy route needs Ubuntu 24.04 and Harmonic, so only switch if the lab's Go2 EDU runs Jazzy. Spawn at `wp_01`: x 1.6, y 15.0, z ≈ 0.31 (base height 0.299 m plus a margin), yaw 0.
2. **Keyboard teleop** (`teleop_twist_keyboard` driving `/cmd_vel`). Drive the ramp, steps, steel plate and mud, and check the friction behaviour.
3. **Mapping.** Add a 3D lidar plugin (the EDU's L1 / Mid-360 equivalent) and a depth camera. Run `slam_toolbox` (2D, from a lidar slice) to map the site, and save maps per stage.
4. **Nav2** with that map. Run the waypoint follower over `wp_01`…`wp_12` (poses are in the JSON and in the SDF comments). Use the keepout or costmap filter for `non_traversable` objects (the trench, rebar).
5. **Fake environmental-sensor node** (`rclpy`). It reads `site_metadata.json` and publishes PM2.5, PM10, CO2, O2 and noise at the robot pose using the Gaussian model in `environment.model`, with sensor noise and lag.
6. **Heatmap.** Log readings along the patrol route and plot them over `renders/05_topdown_*.png`. Report site minus reference deltas for each pollutant (`wp_12` is the baseline).
7. **Progress monitoring.** Generate stages 1, 2 and 3 (`-- --stage N`). Scan each with the same route (lidar point cloud plus camera), compare wall and column completion per `grid_id`, and check against the `complete` and `height_m` ground truth in the metadata.
8. **Later:** dynamic workers (actors), movable props as dynamic models, and a stage-change script that applies to a live world.

## Questions for the lab
- What onboard computer is fitted to our Go2 EDU (Jetson Orin NX/Nano?), and which Ubuntu and ROS 2 distro does it run (Humble or Jazzy)?
- Which sensors are fitted: the stock L1 lidar, a Mid-360, a RealSense or other depth camera? Is any air-quality or noise payload mounted yet, and which models (PM, CO2, O2, dB)?
- Are there BIM models or drawings (plans, sections, schedules) of an IIT Bombay site we could use instead of the procedural layout?
- Could someone record a ~5 min ROS 2 bag of the real robot walking a site? It should include lidar, camera, IMU, odometry, joint states and `/tf`, and ideally a few sensor readings. We'd use it to tune friction, noise models and the sim-to-real gap.
