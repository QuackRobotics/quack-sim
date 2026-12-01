<!--
SPDX-FileCopyrightText: 2026 Quack Robotics contributors
SPDX-License-Identifier: CC-BY-SA-4.0
-->

# GLB tooling (Luxo, v1.8)

Builds the static neutral-pose GLB (`qk_pose_neutral_v1.8.glb`) for the 3D mirror from the pinned
upstream MJCF in `third_party/open_duck_mini_v2/` (Open_Duck_Mini `b23317a`). No `.glb` is committed.

1. `python scripts/fetch_upstream_meshes.py` (meshes are not in git).
2. `python tools/glb/build_v1_8_glb.py <out.glb> <report.txt>`: robot.xml defaults to the pinned copy and is
   checked against `SHA256SUMS`; the report records its sha256 and the upstream commit.
3. `python tools/glb/inspect_glb.py <file.glb>`: per-node bbox, triangle count, material.
4. `python tools/glb/joint_anchors.py` / `probe_upstream.py`: read-only prints of joint axes, ranges and
   visual geoms at qpos0.

Frame: MuJoCo Z-up to glTF Y-up as (x, y, z) -> (x, z, -y), metres, feet at height 0.
Known limit: every vertex is baked at qpos0 with no joint hierarchy, so this GLB cannot play animations.

`fix_sheet.py` is a one-off patcher for the v1.8 concept sheet hash, kept for the record; candidate for removal.
