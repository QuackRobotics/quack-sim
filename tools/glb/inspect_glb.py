# SPDX-FileCopyrightText: 2026 Quack Robotics contributors
# SPDX-License-Identifier: Apache-2.0
"""Print per-node world bbox (mm), triangle count, material for a GLB (top-level nodes, no hierarchy)."""
import sys
import numpy as np
from glb_io import read_glb, accessor, node_world_matrix

gltf, b = read_glb(sys.argv[1])
mats = gltf.get("materials", [])
allv = []
print(f"nodes {len(gltf['nodes'])} meshes {len(gltf['meshes'])} materials {[m.get('name') for m in mats]}")
for node in gltf["nodes"]:
    if "mesh" not in node:
        continue
    M = node_world_matrix(node)
    tris = 0
    vs = []
    mat = set()
    for p in gltf["meshes"][node["mesh"]]["primitives"]:
        v = accessor(gltf, b, p["attributes"]["POSITION"]).astype(float)
        vs.append(v @ M[:3, :3].T + M[:3, 3])
        if "indices" in p:
            tris += gltf["accessors"][p["indices"]]["count"] // 3
        else:
            tris += len(v) // 3
        mat.add(mats[p["material"]].get("name") if "material" in p else None)
    v = np.vstack(vs)
    allv.append(v)
    lo, hi = v.min(0), v.max(0)
    print(f"{node.get('name'):24s} tris {tris:6d} mat {sorted(map(str, mat))} min_mm {np.round(lo*1000,1)} max_mm {np.round(hi*1000,1)} size_mm {np.round((hi-lo)*1000,1)}")
v = np.vstack(allv)
print("GLOBAL min_mm", np.round(v.min(0) * 1000, 1), "max_mm", np.round(v.max(0) * 1000, 1), "size_mm", np.round((v.max(0) - v.min(0)) * 1000, 1))
