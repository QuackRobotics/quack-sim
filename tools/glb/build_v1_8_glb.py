# SPDX-FileCopyrightText: 2026 Quack Robotics contributors
# SPDX-License-Identifier: Apache-2.0
"""Build qk_pose_neutral_v1.8.glb straight from upstream Open_Duck_Mini@b23317a robot.xml.

Every visual geom is exported with its own world pose from mj_forward at qpos0
(rigid: rotation geom_xmat + translation geom_xpos, scale 1). No procedural parts.
Frame: MuJoCo is Z-up; glTF is Y-up, so vertices are written as (x, z, -y).
The whole model is then shifted so the lowest foot vertex sits at height 0.

Usage: python build_v1_8_glb.py <out.glb> <report.txt> [robot.xml]
robot.xml defaults to the pinned third_party copy; any other file must match SHA256SUMS.
Meshes: run scripts/fetch_upstream_meshes.py first.
"""
import struct
import sys
import mujoco
import numpy as np
from glb_io import write_glb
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

OUT, REPORT = sys.argv[1:3]
XML = sys.argv[3] if len(sys.argv) > 3 else str(PINNED_XML)
XML_SHA256, UPSTREAM_COMMIT = pinned_xml_info(XML)

SLOTS = ["shell_white", "shell_grey", "servo_dark", "screw_metal", "eye_lens"]
RGBA = {
    "shell_white": [0.93, 0.93, 0.91, 1.0],  # RAL 9003-ish
    "shell_grey": [0.78, 0.79, 0.78, 1.0],   # RAL 7035-ish
    "servo_dark": [0.22, 0.24, 0.26, 1.0],   # RAL 7016-ish
    "screw_metal": [0.60, 0.60, 0.62, 1.0],
    "eye_lens": [0.90, 0.95, 1.00, 0.35],
}
DARK = ("wj-wk00", "sg90", "board", "bms", "raspberrypizerow", "bno055", "cell", "holder",
        "usb_c_charger", "power_switch")
METAL = ("palonier", "roll_bearing")
GREY = ("foot_bottom", "roll_motor")


def slot_for(mesh):
    if mesh.startswith(METAL) or any(k in mesh for k in METAL):
        return "screw_metal"
    if mesh.startswith(GREY):
        return "shell_grey"
    if mesh in ("left_antenna_holder", "right_antenna_holder"):
        return "shell_white"
    if any(mesh.startswith(k) for k in DARK):
        return "servo_dark"
    return "shell_white"


m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

MJ_TO_GLTF = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)  # (x,y,z)->(x,z,-y)

parts = []
for g in range(m.ngeom):
    if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
        continue
    mid = m.geom_dataid[g]
    mesh = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mid)
    body = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
    va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
    v_local = m.mesh_vert[va:va + vn].astype(float)
    faces = m.mesh_face[fa:fa + fn].astype(np.uint32)
    R = d.geom_xmat[g].reshape(3, 3)
    t = d.geom_xpos[g].copy()
    v_world = v_local @ R.T + t  # MuJoCo world, Z-up
    parts.append(dict(g=g, mesh=mesh, body=body, R=R, t=t, v=v_world, f=faces, slot=slot_for(mesh)))

zmin = min(p["v"][:, 2].min() for p in parts)
for p in parts:
    p["v"][:, 2] -= zmin

# ---------- report (MuJoCo Z-up frame, ground-shifted) ----------
lines = [f"source {XML}", f"robot.xml sha256 {XML_SHA256}", f"upstream Open_Duck_Mini commit {UPSTREAM_COMMIT}", f"mj_forward at qpos0, geoms exported {len(parts)}, ground shift dz = {-zmin:.6f} m"]
allv = np.vstack([p["v"] for p in parts])
body_v = np.vstack([p["v"] for p in parts if p["mesh"] != "antenna"])
lines.append(f"overall bbox mm (x,y,z) min {np.round(allv.min(0)*1000,1)} max {np.round(allv.max(0)*1000,1)}")
lines.append(f"height foot-sole -> top of head (antennas excluded) = {body_v[:,2].max()*1000:.1f} mm")
lines.append(f"height foot-sole -> antenna tip (antennas included) = {allv[:,2].max()*1000:.1f} mm")
top = max((p for p in parts if p["mesh"] != "antenna"), key=lambda p: p["v"][:, 2].max())
lines.append(f"highest non-antenna part: geom {top['g']} mesh {top['mesh']} body {top['body']}")
for p in parts:
    if p["mesh"] != "antenna":
        continue
    T = np.eye(4)
    T[:3, :3] = p["R"]
    T[:3, 3] = p["t"] - np.array([0, 0, zmin])
    lo, hi = p["v"].min(0), p["v"].max(0)
    lines.append(f"\nantenna geom {p['g']} body {p['body']}  scale (1,1,1)  det(R) = {np.linalg.det(p['R']):.6f}")
    lines.append("4x4 mesh->world (MuJoCo Z-up, ground-shifted, metres):")
    lines.append(np.array2string(T, precision=6, suppress_small=True))
    lines.append(f"bbox min mm {np.round(lo*1000,1)} max mm {np.round(hi*1000,1)} size mm {np.round((hi-lo)*1000,1)}")
    lines.append(f"triangles {len(p['f'])}  vertices {len(p['v'])}")

# ---------- GLB ----------
blob = bytearray()
gltf = {"asset": {"version": "2.0", "generator": "luxo build_v1_8_glb.py (upstream b23317a)"},
        "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [], "accessors": [],
        "bufferViews": [], "buffers": [],
        "materials": [{"name": s, "pbrMetallicRoughness": {"baseColorFactor": RGBA[s],
                       "metallicFactor": 0.6 if s == "screw_metal" else 0.0,
                       "roughnessFactor": 0.35 if s == "screw_metal" else 0.8},
                       **({"alphaMode": "BLEND"} if s == "eye_lens" else {})} for s in SLOTS]}


def add_view(arr, target):
    global blob
    while len(blob) % 4:
        blob += b"\x00"
    off = len(blob)
    raw = arr.tobytes()
    blob += raw
    gltf["bufferViews"].append({"buffer": 0, "byteOffset": off, "byteLength": len(raw), "target": target})
    return len(gltf["bufferViews"]) - 1


names = {}
for p in parts:
    v = (p["v"] @ MJ_TO_GLTF.T).astype(np.float32)
    f = p["f"]
    # flat-ish normals: area-weighted vertex normals
    tri = v[f]
    fnrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    vn = np.zeros_like(v)
    for k in range(3):
        np.add.at(vn, f[:, k], fnrm)
    ln = np.linalg.norm(vn, axis=1, keepdims=True)
    vn = (vn / np.where(ln == 0, 1, ln)).astype(np.float32)
    pv = add_view(v, 34962)
    gltf["accessors"].append({"bufferView": pv, "componentType": 5126, "count": len(v), "type": "VEC3",
                              "min": v.min(0).tolist(), "max": v.max(0).tolist()})
    a_pos = len(gltf["accessors"]) - 1
    nv = add_view(vn, 34962)
    gltf["accessors"].append({"bufferView": nv, "componentType": 5126, "count": len(vn), "type": "VEC3"})
    a_nrm = len(gltf["accessors"]) - 1
    iv = add_view(f.reshape(-1).astype(np.uint32), 34963)
    gltf["accessors"].append({"bufferView": iv, "componentType": 5125, "count": f.size, "type": "SCALAR"})
    a_idx = len(gltf["accessors"]) - 1
    base = f"{p['body']}__{p['mesh']}"
    names[base] = names.get(base, 0) + 1
    name = base if names[base] == 1 else f"{base}_{names[base]}"
    gltf["meshes"].append({"name": name, "primitives": [{"attributes": {"POSITION": a_pos, "NORMAL": a_nrm},
                           "indices": a_idx, "material": SLOTS.index(p["slot"])}]})
    gltf["nodes"].append({"name": name, "mesh": len(gltf["meshes"]) - 1})
    gltf["scenes"][0]["nodes"].append(len(gltf["nodes"]) - 1)

gltf["buffers"].append({"byteLength": len(blob) + ((4 - len(blob) % 4) % 4)})
write_glb(OUT, gltf, bytes(blob))
lines.append(f"\nGLB nodes {len(gltf['nodes'])} meshes {len(gltf['meshes'])} materials {SLOTS}")
lines.append("GLB frame: glTF Y-up (glTF +Y = MuJoCo +Z height, glTF +Z = MuJoCo -Y), metres, feet at Y = 0")
open(REPORT, "w").write("\n".join(lines) + "\n")
print("\n".join(lines))
