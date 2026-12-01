# SPDX-FileCopyrightText: 2026 Quack Robotics contributors
# SPDX-License-Identifier: Apache-2.0
import sys
p = sys.argv[1]
s = open(p, encoding='utf-8').read()
old_h = "sha256 40ac46ff\u20268444e056)"
new_h = "sha256 40ac46ff9047d20cdf1154fba8125512f3ddad12e8ad4ebe0d6517b62754c4e0)"
s = s.replace(old_h, new_h)
assert new_h in s, "hash missing"
old_g = "scale 1). Nothing is procedural, and the antenna holders are included."
new_g = old_g + " **The transforms are baked into the vertex positions:** no node carries a `matrix`, `translation`, `rotation` or `scale` (0 of 131). The 4\u00d74 matrices below only record the bake."
assert s.count(old_g) == 1, "geometry line not found"
if "baked into the vertex positions" not in s:
    s = s.replace(old_g, new_g)
open(p, 'w', encoding='utf-8').write(s)
print("ok")
