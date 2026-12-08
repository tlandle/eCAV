#!/usr/bin/env python
"""How long a CARLA server needs to deliver the frames of N cameras after one synchronous tick.

    python camera_scaling_bench.py [--port 2000] [--counts 4 8 16 32 64] [--ticks 20] [--res 640 480] [--town Town06]

Spawns N RGB cameras at spawn points of the map, ticks the world in synchronous mode with a 50 ms step and, per
tick, waits until every camera has delivered the frame of that tick. Reports, per N: the duration of world.tick(),
the time from the return of the tick to the first, the median and the last frame, the last frame over N (ms per
camera), and the rank correlation between the creation order of the cameras and the arrival order of their frames
(1.0: frames arrive in creation order)."""
import argparse
import statistics as st
import threading
import time

import carla

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=2000)
ap.add_argument("--counts", type=int, nargs="*", default=[4, 8, 16, 32, 64])
ap.add_argument("--ticks", type=int, default=20)
ap.add_argument("--res", type=int, nargs=2, default=[640, 480])
ap.add_argument("--town", default="Town06")
ap.add_argument("--label", default="")
a = ap.parse_args()

client = carla.Client("127.0.0.1", a.port); client.set_timeout(180.0)
world = client.get_world()
if a.town and a.town not in world.get_map().name:
    world = client.load_world(a.town)
s = world.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.05; world.apply_settings(s)
bp = world.get_blueprint_library().find("sensor.camera.rgb")
bp.set_attribute("image_size_x", str(a.res[0])); bp.set_attribute("image_size_y", str(a.res[1])); bp.set_attribute("fov", "100")
pts = world.get_map().get_spawn_points()
lock = threading.Lock(); got = {}
cams = []


def cb(i):
    def f(img):
        with lock:
            got[i] = (img.frame, time.time())
    return f


def spearman(order):
    n = len(order)
    if n < 3:
        return float("nan")
    d2 = sum((i - r) ** 2 for i, r in enumerate(order))
    return 1.0 - 6.0 * d2 / (n * (n * n - 1))


try:
    for n in a.counts:
        while len(cams) < n:
            t = pts[len(cams) % len(pts)]; t.location.z += 2.0
            c = world.spawn_actor(bp, t); c.listen(cb(len(cams))); cams.append(c)
        for _ in range(5):
            world.tick(); time.sleep(0.5)
        tick_ms, first, med, last, rho = [], [], [], [], []
        for k in range(a.ticks):
            t0 = time.time(); frame = world.tick(); t1 = time.time()
            end = t1 + 120
            while time.time() < end:
                with lock:
                    done = sum(1 for i in range(n) if got.get(i, (0, 0))[0] >= frame)
                if done == n:
                    break
                time.sleep(0.0005)
            with lock:
                arr = [(got[i][1], i) for i in range(n)]
            ts = sorted(arr)
            tick_ms.append((t1 - t0) * 1000); first.append((ts[0][0] - t1) * 1000); med.append((ts[n // 2][0] - t1) * 1000); last.append((ts[-1][0] - t1) * 1000)
            rank = {i: r for r, (_, i) in enumerate(ts)}
            rho.append(spearman([rank[i] for i in range(n)]))
        print("%s N %4d  tick() %7.1f ms | after the tick: first %7.1f median %7.1f last %7.1f ms | %5.2f ms per camera | creation-order rank correlation %.2f"
              % (a.label, n, st.mean(tick_ms), st.mean(first), st.mean(med), st.mean(last), st.mean(last) / n, st.mean(rho)), flush=True)
finally:
    for c in cams:
        try:
            c.stop(); c.destroy()
        except Exception:
            pass
    s = world.get_settings(); s.synchronous_mode = False; s.fixed_delta_seconds = None; world.apply_settings(s)
