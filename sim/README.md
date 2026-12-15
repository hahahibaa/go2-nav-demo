# Go2 construction-site simulation (Blender → Gazebo)

This is a procedural 40 m × 30 m construction site for Unitree Go2 EDU work: navigation, progress monitoring and environmental sensing, compared against an outside reference area. Scripts build the whole scene, so nothing depends on clicking in the Blender GUI.

Tested on Windows 11 with Blender 5.2.0 LTS (Eevee, RTX 3050 4 GB). The Gazebo test ran in WSL2 Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress (`ign gazebo` 6.18).

## Layout (metres, Z up, gate on the west fence at x = 0, y = 13–17)

| Zone | Where | Contents |
|---|---|---|
| **Completed** (`zone_completed`) | x 2–17.6, y 17–29 | Two-storey frame on a concrete apron: slabs, columns, full block walls with windows and doors, a finished 18-step exterior staircase with handrail and landing |
| **In progress** (`zone_in_progress`) | x 17.6–40 | 0.5 m slab with a 3×4 column grid at 6 m spacing. Partial columns have rebar. Also block walls, 2 scaffolds, formwork, block pallets, cement bags, a cutting station, a debris pile, a 0.5 m trench with a steel road plate, a 15° ramp, 3 steps, puddles, mud and a parked excavator |
| **Outside reference** (`zone_reference`) | x −22 to −6, y 6–24 (outside the fence) | Grass, a roped boundary and a fixed reference air-quality mast, for baseline readings |
| Yard / common (`site_common`) | rest of the site | Hoarding fence, open gate, site cabin, generator, 3 floodlight towers |

Objects are named `<class>_<NN>`, for example `column_07`, `rebar_03`, `scaffold_02`, `worker_01`, `excavator_01` and `debris_01`. Each one carries custom properties: `sem_class`, `zone`, `static`, `mass_kg` for movable items, `surface`, `mu` and `traversability` for ground, plus `height_m`, `complete` and `grid_id` for columns and walls.

Other collections:
- `collision` holds a `<name>_col` proxy for every visual object (box, convex hull, or the mesh itself for ground).
- `env_sources` holds one sphere empty per emitter, with radius = plume σ.
- `waypoints` holds `wp_01`…`wp_12` as arrow empties.
- `go2` holds the robot under `go2_root`.

## Regenerate

```powershell
cd "$HOME\go2_construction_sim"
$B = "C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"
python scripts\fetch_textures.py                       # once: CC0 Poly Haven textures + HDRI (optional)
& $B -b --factory-startup -P generate_site.py           # STAGE from the top of the script (default 2)
& $B -b --factory-startup -P generate_site.py -- --stage 3
```

The generator writes `construction_site_stage{N}.blend` and `site_metadata_stage{N}.json`. Stage 2 also writes `site_metadata.json`. To change parameters (stage, site size, column grid, trench, ramp angle, reference-zone box, seed), edit the block at the top of `generate_site.py`.

**Progress stages:** in the in-progress zone, `STAGE = 1` gives columns only, mostly partial with rebar and formwork. `STAGE = 2` adds partial block walls and scaffolding. `STAGE = 3` has walls mostly at full height, all columns complete and a ring beam.

Without `assets/polyhaven` the materials fall back to procedural colours with noise bump.

## Render

```powershell
& $B -b construction_site_stage2.blend -P render.py                         # 5 shots, 1920x1080
& $B -b construction_site_stage2.blend -P render.py -- --shots aerial,night --preview
& $B -b construction_site_stage2.blend -P render.py -- --shots aerial --flythrough   # + 10 s MP4
```

Output goes to `renders/`:
- `01_aerial_overview`
- `02_robot_eye`
- `03_dusty_day` (localised volumetric dust at the PM10 sources)
- `04_night_floodlights`
- `06_flythrough_stage2.mp4`: 10 s, 1280x720, H.264 (`--flythrough`)
- `07_progress_stages_1_2_3.png`: side-by-side crops of the three stage aerials
- `05_topdown` and `05_overlay_diagram`: zones, waypoint route, and emitters as circles sized by σ. The overlay is drawn by `overlay.py` (matplotlib) from the JSON.

## Exports + Gazebo

```powershell
& $B -b construction_site_stage2.blend -P export_site.py
```

This writes into `exports/`:
- `site_visual.glb/.obj`
- `site_collision.glb/.obj`
- `go2_standing.glb`
- `collision/*.obj`: one file per ground patch, plus `obstacles_col.obj`

It also writes `construction_site.sdf` (static world, sun, per-patch friction, waypoints as comments). The SDF has no `<plugin>` tags, so it loads in either Gazebo version:

```bash
# in WSL, from /mnt/c/Users/<you>/go2_construction_sim
ign gazebo construction_site.sdf          # Fortress (Humble)  — verified headless: ign gazebo -s -r --iterations 500
gz sim construction_site.sdf              # Garden / Harmonic (Jazzy)
```

## RViz2 view (ROS 2 Humble, WSL)

The Gazebo GUI doesn't render in this WSL setup, so the site is also published for RViz2. Launch it from a WSL terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 launch "/mnt/c/Users/HIBA KHAN/go2_construction_sim/ros/view_site.launch.py"                 # top-down overview
ros2 launch "/mnt/c/Users/HIBA KHAN/go2_construction_sim/ros/view_site.launch.py" view:=closeup   # Go2 at the gate
```

The launch starts four things:
- `ros/site_viz.py`: a latched (transient_local) `/site_markers` MarkerArray in frame `map`, plus `/joint_states` for the Go2 standing pose.
- `robot_state_publisher` with the Go2 URDF.
- A static transform `map → base_link` at wp_01.
- `rviz2` with `ros/site_<view>.rviz`.

Marker namespaces can be toggled in the Displays panel under "Site + route + sources":
- `site/<zone>`: one coloured STL per (zone, material).
- `lawn`.
- `zones`: outlines and labels.
- `route`: flat waypoint discs, numbers, and the loop.
- `sources`: domes of radius σ at local ground level, a dot at the emission height, and labels.

| File | Purpose |
|---|---|
| `ros/export_rviz_meshes.py` | Blender: site → `ros/meshes/site/*.stl` (world coords, Z-up) + colours in `ros/meshes/manifest.json`; Go2 → `ros/meshes/go2/*.stl` |
| `ros/mjcf_to_urdf.py` | Menagerie `go2.xml` → `ros/go2.urdf.in` (body tree, joint axes and limits, inertials; empty `base_link` root) |
| `ros/take_screenshots.sh` | Launches each view, grabs the RViz 3D panel into `renders/rviz_<view>.png`, shuts down |

The project path contains a space, which `file://` mesh URIs don't handle well. The launch file therefore creates a symlink `~/.go2_site_link` pointing at the project and uses that for every path.

After regenerating the site, refresh the RViz assets:

```powershell
& $B -b construction_site_stage2.blend -P ros/export_rviz_meshes.py
python ros/mjcf_to_urdf.py
```

## Metadata (`site_metadata.json`)

- `surfaces`: mu and traversability per ground type. These are starting estimates: concrete 0.9, grass 0.7, gravel 0.6, steel plate 0.5, water 0.35, mud 0.3.
- `environment`: backgrounds for the reference zone and the site, plus 11 emitters, each with `id`, `type` (PM2.5, PM10, CO2, noise_dB, O2_pct), `position`, `emission` and `sigma_m`. There is a Gaussian fake-sensor model string, and noise sums in the dB domain.
- `waypoints`: 12 poses with descriptions.
- `robot`: Go2 spawn pose and base height (0.299 m).
- `objects`: every object with its class, zone, static/mass, world bbox, collision proxy and surface fields.

## Sources and licences

- Go2 meshes and MJCF come from [google-deepmind/mujoco_menagerie `unitree_go2`](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2) (BSD-3-Clause, see `assets/go2_menagerie/LICENSE`). `go2_import.py` assembles the robot from the MJCF body tree and the `home` keyframe. No part is hand-placed.
- Textures and the HDRI (`kloofendal_48d_partly_cloudy_puresky`) are CC0 from [Poly Haven](https://polyhaven.com). `assets/polyhaven/manifest.json` lists them.
