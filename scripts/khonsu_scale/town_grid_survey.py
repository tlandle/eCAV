#!/usr/bin/env python3
"""Road and junction density of a CARLA town for a grid of square locales.

Offline (no CARLA): the town's OpenDRIVE file is converted with SUMO's
netconvert, then the junction-anchored partition of scripts/metro/pneuma_survey.py
gives junction anchors and lane length. Reports, per tile of a candidate grid,
lane-km and junction anchors, and the densest NX x NY windows of the whole map.
Coordinates are printed in CARLA's frame (x, y = -OpenDRIVE y); confirm the
mapping against CARLA's waypoint API before a scenario is generated from it.

Usage: town_grid_survey.py --xodr Town12.xodr --work DIR [--tile 300] [--nx 4 --ny 2]
       [--origin X,Y]   (CARLA coordinates of the candidate grid's low-x, low-y corner)
Env: metro_env (sumolib, netconvert on PATH).
"""
import argparse, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "metro"))
import sumolib, pneuma_survey as ps

ap = argparse.ArgumentParser()
ap.add_argument("--xodr", required=True); ap.add_argument("--work", required=True)
ap.add_argument("--tile", type=float, default=300.0); ap.add_argument("--nx", type=int, default=4); ap.add_argument("--ny", type=int, default=2)
ap.add_argument("--origin", default=""); ap.add_argument("--top", type=int, default=8)
a = ap.parse_args(); os.makedirs(a.work, exist_ok=True)
netf = os.path.join(a.work, os.path.basename(a.xodr)[:-5] + ".net.xml")
if not os.path.exists(netf):
    subprocess.run(["netconvert", "--opendrive-files", a.xodr, "-o", netf, "--offset.disable-normalization", "--no-turnarounds"], check=True,
                   stdout=open(netf + ".log", "w"), stderr=subprocess.STDOUT)
net = sumolib.net.readNet(netf, withInternal=False); P = ps.partition(net)
(x0, y0), (x1, y1) = net.getBBoxXY(); A = np.array(list(P["anchors"].values())); T = a.tile
print(f"net bbox OpenDRIVE x[{x0:.0f},{x1:.0f}] y[{y0:.0f},{y1:.0f}] offset {net.getLocationOffset()} | junction anchors {len(A)} lane-km {P['lane_km']:.1f}")
ix0 = int(np.floor(x0 / T)); iy0 = int(np.floor(y0 / T)); nx = int(np.ceil(x1 / T)) - ix0; ny = int(np.ceil(y1 / T)) - iy0
MID, LEN = [], []
for e in net.getEdges(withInternal=False):
    s = np.array(e.getShape()); MID.append((s[1:] + s[:-1]) / 2); LEN.append(np.hypot(np.diff(s[:, 0]), np.diff(s[:, 1])) * e.getLaneNumber() / 1000.0)
MID = np.concatenate(MID); LEN = np.concatenate(LEN)
def lane_km(xa, xb, ya, yb): return float(LEN[(MID[:, 0] >= xa) & (MID[:, 0] < xb) & (MID[:, 1] >= ya) & (MID[:, 1] < yb)].sum())
def anchors(xa, xb, ya, yb): return int(((A[:, 0] >= xa) & (A[:, 0] < xb) & (A[:, 1] >= ya) & (A[:, 1] < yb)).sum())
if a.origin:
    ox, oy = [float(v) for v in a.origin.split(",")]
    print(f"candidate {a.nx} x {a.ny} grid at CARLA ({ox:.0f}, {oy:.0f}), tile {T:.0f} m: lane-km | junction anchors")
    for r in range(a.ny):
        for c in range(a.nx):
            xa, xb = ox + c * T, ox + (c + 1) * T; ca, cb = oy + r * T, oy + (r + 1) * T
            print(f"  col {c} row {r} x[{xa:.0f},{xb:.0f}] y[{ca:.0f},{cb:.0f}]: {lane_km(xa, xb, -cb, -ca):5.2f} | {anchors(xa, xb, -cb, -ca)}")
    print(f"  total: {lane_km(ox, ox + a.nx * T, -(oy + a.ny * T), -oy):.2f} lane-km | {anchors(ox, ox + a.nx * T, -(oy + a.ny * T), -oy)} anchors")
G = np.zeros((nx, ny)); J = np.zeros((nx, ny))
np.add.at(G, ((MID[:, 0] // T).astype(int) - ix0, (MID[:, 1] // T).astype(int) - iy0), LEN)
np.add.at(J, ((A[:, 0] // T).astype(int) - ix0, (A[:, 1] // T).astype(int) - iy0), 1)
best = sorted(((J[i:i + a.nx, j:j + a.ny].sum(), G[i:i + a.nx, j:j + a.ny].sum(), G[i:i + a.nx, j:j + a.ny].min(), J[i:i + a.nx, j:j + a.ny].min(), (ix0 + i) * T, (iy0 + j) * T)
               for i in range(nx - a.nx + 1) for j in range(ny - a.ny + 1)), reverse=True)
print(f"densest {a.nx} x {a.ny} windows by junction anchors: junctions | lane-km | min lane-km per tile | min junctions per tile | CARLA x | CARLA y")
for b in best[:a.top]:
    print(f"  {int(b[0]):3d} | {b[1]:5.1f} | {b[2]:4.2f} | {int(b[3])} | x[{b[4]:.0f},{b[4] + a.nx * T:.0f}] | y[{-(b[5] + a.ny * T):.0f},{-b[5]:.0f}]")
