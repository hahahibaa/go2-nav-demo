#!/usr/bin/env bash
# Re-run the whole pipeline. Needs the dataset in $CIVIL_DATA (default ~/data/civil: bag/, calibration/).
# usage: ./run_all.sh [--skip-slam]     (skip-slam reuses out/poses.npz + out/civil_map.ply)
set -euo pipefail
cd "$(dirname "$0")"
[ -d venv ] || { python3 -m venv venv; venv/bin/pip install -q -r requirements.txt; }
source venv/bin/activate
mkdir -p out

python c1_bag_report.py                         # C1 data check            -> out/bag_report.txt
if [ "${1:-}" != "--skip-slam" ]; then
  python c2_slam.py                             # C2 KISS-ICP + map        -> out/civil_map.ply, poses.npz, odom.npz
fi
python c3_floorplans.py                         # C3 floor plans (PGM/YAML/PNG)
python c2_figs.py                               # C2 figures (needs floor_meta.json from C3)
python c4_patrol.py                             # C4 own patrol paths + comparison
python c5_explore_demo.py                       # C5 exploration sims, videos, persistent memory
python s1_change.py                             # S1 change detection
python s2_poi.py                                # S2 POI mode
python s3_camera.py                             # S3 camera snapshots
python s4_handcoded.py                          # hand-coded route vs own route (comparison only)
python collect.py                               # copy numbered deliverables + write RESULTS.md numbers
