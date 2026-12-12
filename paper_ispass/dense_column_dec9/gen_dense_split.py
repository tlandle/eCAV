#!/usr/bin/env python
"""Dec 10: scenario files for two more sharing arms of the dense column study, written from the timed sharing files
(scp_denset_<N>ego) by changing the edge timing options only.

  scp_densec_<N>ego  computation: measured execution time and service occupancy, ideal radio
                     (compute_delay=measured, service_occupancy=on, use_ns3_lut=false, lut_dl=false)
  scp_denser_<N>ego  radio: the ns-3 table for uplink and downlink, no execution time
                     (compute_delay=zero, service_occupancy=off, use_ns3_lut=true, lut_dl=true)

The options are in the file for the reason given in scp_denset: as --edge-kv they make the run directory name longer
than 255 bytes. The script checks that the parsed files differ from scp_denset in these keys and the name only.
"""
import os
import sys

import yaml

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ecav", "scenario_testing")
KEYS = ("compute_delay", "use_ns3_lut", "lut_dl", "lut_plus_configured", "service_occupancy")
ARMS = {
    "densec": {"use_ns3_lut: true": "use_ns3_lut: false", "lut_dl: true": "lut_dl: false",
               "lut_plus_configured: true": "lut_plus_configured: false"},
    "denser": {"compute_delay: measured": "compute_delay: zero", "service_occupancy: 'on'": "service_occupancy: 'off'"},
}
NOTE = {
    "densec": "computation variant of the timed sharing arm (measured execution time and service occupancy, ideal radio)",
    "denser": "radio variant of the timed sharing arm (ns-3 table for uplink and downlink, no execution time)",
}


def strip(d):
    """The parsed file without the name, the description and the timing keys."""
    if isinstance(d, dict):
        return {k: strip(v) for k, v in d.items() if k not in KEYS + ("scenario_name", "description")}
    if isinstance(d, list):
        return [strip(v) for v in d]
    return d


def timing(d, out):
    if isinstance(d, dict):
        if "compute_delay" in d:
            out.append({k: d.get(k) for k in KEYS})
        for v in d.values():
            timing(v, out)
    elif isinstance(d, list):
        for v in d:
            timing(v, out)
    return out


for n in (8, 16):
    src_yaml = os.path.join(ROOT, "config_yaml", f"scp_denset_{n}ego.yaml")
    src_py = os.path.join(ROOT, f"scp_denset_{n}ego.py")
    text = open(src_yaml).read()
    base = yaml.safe_load(text)
    for arm, repl in ARMS.items():
        body = text.replace(f"scenario_name: scp_denset_{n}ego", f"scenario_name: scp_{arm}_{n}ego")
        for a, b in repl.items():
            if body.count(a) != 1:
                sys.exit(f"{src_yaml}: expected one '{a}', found {body.count(a)}")
            body = body.replace(a, b)
        new = yaml.safe_load(body)
        if strip(new) != strip(base):
            sys.exit(f"{arm} {n}: the file differs from scp_denset outside the timing keys")
        if new["scenario_name"] != f"scp_{arm}_{n}ego":
            sys.exit(f"{arm} {n}: scenario name not set")
        with open(os.path.join(ROOT, "config_yaml", f"scp_{arm}_{n}ego.yaml"), "w") as f:
            f.write(body)
        py = open(src_py).read().replace(f"timed sharing variant (scp_denset_{n}ego.yaml)",
                                         f"{NOTE[arm]} (scp_{arm}_{n}ego.yaml)")
        with open(os.path.join(ROOT, f"scp_{arm}_{n}ego.py"), "w") as f:
            f.write(py)
        print(f"scp_{arm}_{n}ego: {timing(new, [])}  (scp_denset: {timing(base, [])})")
