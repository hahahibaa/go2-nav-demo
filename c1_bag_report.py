"""C1: topics, counts, durations and point-cloud sanity checks -> out/bag_report.txt"""
import numpy as np
from common import OUT, open_bag, cloud_arrays, stamp_s, LIDAR_CLOCK_OFFSET

lines = []


def p(s=""):
    print(s)
    lines.append(s)


with open_bag() as rd:
    p(f"bag: {rd.paths}")
    p(f"duration: {rd.duration * 1e-9:.1f} s   start: {rd.start_time * 1e-9:.3f}   messages: {rd.message_count}")
    p()
    p(f"{'topic':42s} {'type':36s} {'count':>8s} {'rate Hz':>8s}")
    dur = rd.duration * 1e-9
    for c in sorted(rd.connections, key=lambda c: c.topic):
        p(f"{c.topic:42s} {c.msgtype:36s} {c.msgcount:8d} {c.msgcount / dur:8.1f}")

    lid = [c for c in rd.connections if c.topic == "/lidar_points"][0]
    n_scans = lid.msgcount
    pick = set(np.linspace(0, n_scans - 1, 12).astype(int).tolist())
    p()
    p("point-cloud sanity check on 12 scans spread over the recording")
    p(f"{'scan':>5s} {'points':>7s} {'NaN %':>6s} {'valid':>6s} {'z min':>7s} {'z max':>7s} {'range max':>9s} {'scan dur s':>10s} {'hdr-ptstamp s':>14s}")
    stats = []
    for i, (c, t, raw) in enumerate(rd.messages(connections=[lid])):
        if i not in pick:
            continue
        msg = rd.deserialize(raw, c.msgtype)
        a = cloud_arrays(msg)
        xyz = np.c_[a["x"], a["y"], a["z"]]
        bad = ~np.isfinite(xyz).all(1)
        ok = xyz[~bad]
        rng = np.linalg.norm(ok, axis=1)
        ts = a["timestamp"][~bad]
        hdr = stamp_s(msg.header)
        stats.append((len(xyz), bad.mean()))
        p(f"{i:5d} {len(xyz):7d} {100 * bad.mean():6.1f} {len(ok):6d} {ok[:, 2].min():7.2f} {ok[:, 2].max():7.2f} "
          f"{rng.max():9.1f} {ts.max() - ts.min():10.3f} {hdr - (ts.min() + LIDAR_CLOCK_OFFSET):14.3f}")
        if i == min(pick):
            p(f"      fields: {[(f.name, f.offset, f.datatype) for f in msg.fields]}  point_step={msg.point_step}  frame={msg.header.frame_id}  is_dense={msg.is_dense}")
            p(f"      intensity {np.nanmin(a['intensity']):.1f}..{np.nanmax(a['intensity']):.1f}  ring {a['ring'].min()}..{a['ring'].max()}")
    s = np.array(stats)
    p()
    p(f"mean points/scan {s[:, 0].mean():.0f}, mean NaN fraction {100 * s[:, 1].mean():.1f} %")
open(OUT / "bag_report.txt", "w").write("\n".join(lines) + "\n")
