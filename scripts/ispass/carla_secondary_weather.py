#!/usr/bin/env python
"""Give a CARLA secondary server (multi-GPU sensor rendering) the weather of the primary.

    python scripts/ispass/carla_secondary_weather.py <secondary rpc port> [primary rpc port=2000] [host=127.0.0.1]

CARLA 0.9.15 applies set_weather_parameters on the server that receives the call and has no multi-GPU command
for it (CarlaServer.cpp, carla/multigpu/commands.h), so a secondary renders its cameras under the default weather
of the map while the primary holds the weather of the scenario. A map load on the primary is forwarded and starts
a new episode on the secondary, which sets its weather back to the default. This script reads the weather from
the primary's RPC port and writes it to the secondary's (msgpack-rpc, with CARLA's call metadata as the first
argument, as in carla_secondary_fixed_step.py). Run it after the orchestrator has loaded the map and set the weather.
"""
import socket, sys
import msgpack

sec = int(sys.argv[1]); prim = int(sys.argv[2]) if len(sys.argv) > 2 else 2000
host = sys.argv[3] if len(sys.argv) > 3 else "127.0.0.1"


def call(port, method, *params, timeout=30.0):
    s = socket.create_connection((host, port), timeout=timeout)
    s.sendall(msgpack.packb([0, 1, method, [[False]] + list(params)], use_bin_type=True))   # [False]: synchronous call
    u = msgpack.Unpacker(raw=False)
    while True:
        d = s.recv(65536)
        if not d: raise RuntimeError("connection closed by the server")
        u.feed(d)
        for m in u:
            s.close()
            if m[2] is not None: raise RuntimeError(str(m[2]))
            try: return m[3][0][1]       # carla::rpc::Response wraps the value
            except (IndexError, TypeError): return None   # a call that returns nothing


fmt = lambda w: " ".join(f"{x:g}" for x in w)
want = list(call(prim, "get_weather_parameters"))
before = list(call(sec, "get_weather_parameters"))
call(sec, "set_weather_parameters", want)
after = list(call(sec, "get_weather_parameters"))
assert all(abs(a - b) < 1e-4 for a, b in zip(after, want)), (after, want)
st = call(sec, "get_episode_settings")
print(f"secondary {host}:{sec}: weather before [{fmt(before)}] now [{fmt(after)}]; settings synchronous {st[0]} fixed step {st[2]}")
