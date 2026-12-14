#!/usr/bin/env python
"""Dec 13: scenario files for the two timed sharing arms of the dense column study with the detector term of the
execution time taken from calls recorded with the detector alone on the GPU (edge option detector_ms_file).

  scp_denseti_<N>ego  from scp_denset_<N>ego: execution time, service occupancy and the radio tables
  scp_denseci_<N>ego  from scp_densec_<N>ego: execution time and service occupancy, no radio delay

The option is in the file for the reason given in scp_denset: as --edge-kv it makes the run directory name longer
than 255 bytes. The script checks that the parsed files differ from their source in that key and the name only.
"""
import os
import sys

import yaml

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ecav", "scenario_testing")
KEY = "detector_ms_file"
VALUE = "tmp/detector_alone_ms.json"
ARMS = {"denseti": "denset", "denseci": "densec"}


def strip(d):
    if isinstance(d, dict):
        return {k: strip(v) for k, v in d.items() if k not in (KEY, "scenario_name", "description")}
    if isinstance(d, list):
        return [strip(v) for v in d]
    return d


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key:
                out.append(v)
            else:
                find(v, key, out)
    elif isinstance(d, list):
        for v in d:
            find(v, key, out)
    return out


for n in (8, 16):
    for arm, src in ARMS.items():
        text = open(os.path.join(ROOT, "config_yaml", f"scp_{src}_{n}ego.yaml")).read()
        base = yaml.safe_load(text)
        lines = text.split("\n")
        hits = [i for i, l in enumerate(lines) if l.strip() == "compute_delay: measured"]
        if len(hits) != 1:
            sys.exit(f"scp_{src}_{n}ego.yaml: expected one 'compute_delay: measured' line, found {len(hits)}")
        indent = lines[hits[0]][:len(lines[hits[0]]) - len(lines[hits[0]].lstrip())]
        lines.insert(hits[0] + 1, f"{indent}{KEY}: {VALUE}")
        body = "\n".join(lines)
        old_name = f"scenario_name: scp_{src}_{n}ego"
        if body.count(old_name) != 1:
            sys.exit(f"scp_{src}_{n}ego.yaml: scenario name line not found once")
        body = body.replace(old_name, f"scenario_name: scp_{arm}_{n}ego")
        new = yaml.safe_load(body)
        if strip(new) != strip(base) or new["scenario_name"] != f"scp_{arm}_{n}ego" or find(new, KEY, []) != [VALUE]:
            sys.exit(f"{arm} {n}: the file differs from scp_{src} outside the new key and the name")
        with open(os.path.join(ROOT, "config_yaml", f"scp_{arm}_{n}ego.yaml"), "w") as f:
            f.write(body)
        py = open(os.path.join(ROOT, f"scp_{src}_{n}ego.py")).read()
        if py.count(f"(scp_{src}_{n}ego.yaml)") != 1:
            sys.exit(f"scp_{src}_{n}ego.py: yaml name not found once in the docstring")
        py = py.replace(f"(scp_{src}_{n}ego.yaml)", f", detector term from calls recorded with the detector alone (scp_{arm}_{n}ego.yaml)")
        with open(os.path.join(ROOT, f"scp_{arm}_{n}ego.py"), "w") as f:
            f.write(py)
        t = {k: find(new, k, []) for k in ("compute_delay", "service_occupancy", "use_ns3_lut", "lut_dl", "lut_plus_configured", KEY)}
        print(f"scp_{arm}_{n}ego: {t}")
