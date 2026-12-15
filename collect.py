"""Copy the numbered deliverables to the Windows Desktop folder (local only - the data is IIT Bombay's)."""
import os
import shutil
from pathlib import Path

from common import OUT, FIG

# local only: contains data-derived files (point cloud, real-floor maps). Never commit this folder.
DEST = Path(os.environ.get("RESULTS_DIR", Path(__file__).parent / "results"))
DEST.mkdir(parents=True, exist_ok=True)
V = OUT / "videos"
ITEMS = [
    (OUT / "bag_report.txt", "01_bag_report.txt"),
    (FIG / "map_topview.png", "02_map_topview.png"),
    (FIG / "map_sideview.png", "03_map_sideview_two_floors.png"),
    (FIG / "trajectory_comparison.png", "04_trajectory_kissicp_vs_odom.png"),
    (FIG / "floorplan_lower.png", "05_floorplan_lower.png"),
    (FIG / "floorplan_upper.png", "06_floorplan_upper.png"),
    (FIG / "patrol_lower.png", "07_patrol_lower.png"),
    (FIG / "patrol_upper.png", "08_patrol_upper.png"),
    (FIG / "compare_lower.png", "09_compare_lower.png"),
    (FIG / "compare_upper.png", "10_compare_upper.png"),
    (FIG / "multifloor_route.png", "11_multifloor_route.png"),
    (V / "construction_site_exploration.mp4", "12_explore_construction_site.mp4"),
    (FIG / "construction_site_final.png", "13_explore_construction_site_final.png"),
    (V / "lower_floor_exploration.mp4", "14_explore_real_lower_floor.mp4"),
    (FIG / "lower_floor_final.png", "15_explore_real_lower_floor_final.png"),
    (V / "upper_floor_exploration.mp4", "16_explore_real_upper_floor.mp4"),
    (FIG / "upper_floor_final.png", "17_explore_real_upper_floor_final.png"),
    (FIG / "change_detection.png", "18_stretch_change_detection.png"),
    (FIG / "poi_route.png", "19_stretch_poi_route.png"),
    (FIG / "camera_snapshots.png", "20_stretch_camera_snapshots.png"),
    (FIG / "handcoded_vs_own.png", "21_handcoded_vs_own_route.png"),
]
for src, name in ITEMS:
    if src.exists():
        shutil.copy2(src, DEST / name)
    else:
        print("missing:", src)
for f in (OUT / "floors").glob("floor_*"):
    (DEST / "nav2_maps").mkdir(exist_ok=True)
    shutil.copy2(f, DEST / "nav2_maps" / f.name)
for f in (OUT / "civil_map.ply",):
    if f.exists():
        shutil.copy2(f, DEST / f.name)
if (OUT / "site_memory").exists():
    shutil.copytree(OUT / "site_memory", DEST / "site_memory", dirs_exist_ok=True)
print("copied to", DEST)
