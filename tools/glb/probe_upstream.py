# SPDX-FileCopyrightText: 2026 Quack Robotics contributors
# SPDX-License-Identifier: Apache-2.0
"""Probe upstream Open_Duck_Mini@b23317a robot.xml: actuators, keyframes, visual geoms."""
import sys
import mujoco
import pathlib as _pl
import hashlib as _hl
import re as _re

ROOT = _pl.Path(__file__).resolve().parents[2]
MODEL_DIR = ROOT / "third_party" / "open_duck_mini_v2"
PINNED_XML = MODEL_DIR / "robot.xml"


def pinned_xml_info(xml_path):
    """Return (sha256, upstream_commit) and fail if robot.xml is not the pinned copy."""
    xml_path = _pl.Path(xml_path)
    digest = _hl.sha256(xml_path.read_bytes()).hexdigest()
    sums = dict(reversed(l.split(maxsplit=1)) for l in (MODEL_DIR / "SHA256SUMS").read_text().splitlines() if l.strip())
    if sums.get("robot.xml") != digest:
        raise SystemExit(f"robot.xml sha256 {digest} != pinned {sums.get('robot.xml')} (third_party SHA256SUMS)")
    m = _re.search(r"Commit: `([0-9a-f]{40})`", (MODEL_DIR / "UPSTREAM.md").read_text())
    return digest, (m.group(1) if m else "UNKNOWN")
import numpy as np

XML = sys.argv[1] if len(sys.argv) > 1 else str(PINNED_XML)
m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print("nu", m.nu, "ngeom", m.ngeom, "nmesh", m.nmesh, "nkey", m.nkey)
for i in range(m.nkey):
    print("key", i, mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_KEY, i))
print("qpos root", np.round(d.qpos[:7], 4))
for g in range(m.ngeom):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
    body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
    mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else "-"
    print(g, name, body, "type", m.geom_type[g], "group", m.geom_group[g], "contype", m.geom_contype[g], "mesh", mesh, "z", np.round(d.geom_xpos[g][2], 3))
