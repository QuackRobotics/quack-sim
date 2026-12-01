# SPDX-FileCopyrightText: 2026 Quack Robotics contributors
# SPDX-License-Identifier: Apache-2.0
"""Print actuator order and world joint anchors (mm, ground-shifted by lowest geom vertex) at qpos0."""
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

m = mujoco.MjModel.from_xml_path(sys.argv[1] if len(sys.argv) > 1 else str(PINNED_XML))
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
zmin = min((m.mesh_vert[m.mesh_vertadr[m.geom_dataid[g]]:m.mesh_vertadr[m.geom_dataid[g]] + m.mesh_vertnum[m.geom_dataid[g]]]
            @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])[:, 2].min()
           for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH)
print(f"nu {m.nu}  ground z (lowest vertex) = {zmin:.4f} m")
for i in range(m.nu):
    j = m.actuator_trnid[i, 0]
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    p = d.xanchor[j].copy()
    p[2] -= zmin
    lo, hi = np.degrees(m.jnt_range[j])
    print(f"{i:2d} {name:16s} anchor_mm {np.round(p*1000,1)} axis_world {np.round(d.xaxis[j],3)} range_deg [{lo:.0f}, {hi:.0f}]")
