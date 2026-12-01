# Projector clearance tooling (Atlas)

Clearance between the left-shoulder projector tube (Woz quack-hardware #8 90bde49: Ø12×50, lens face (46, −45, 115.9) mm
in trunk_assembly, 8° down, enlarged to r 7.2 mm) and every moving neck/head/antenna mesh vertex of upstream
Open Duck Mini v2 robot.xml b23317a. Run from this folder with `<robot_dir>` = the b23317a `open_duck_mini_v2` robot dir.

- `projclear.py`, `stlvol.py`: Woz's FK and STL loader (quack-hardware 510e662), unchanged.
- `table.py`: 5° grid over full ranges; stage 3 gives margin m. Rule: target allowed iff min over the 16 enclosing nodes ≥ 4 + m.
- `permesh.py`: per-mesh breakdown of the negative nodes.
- `fk_sign.py`: sign of each head joint (+5° → front vertex motion).
- `table.log`, `permesh.log`: results of the 2026-11-24 run (m = 1.73 mm → threshold 5.73 mm).
- `rollbox.py` + `run.sh` + `rollbox.log`: roll-band cases on the final table (cell rule, bar 5.73 mm), boxes A (interim) and B (HAL clamp); sim head mesh.
- `rollbox_halfine.py/.log`: Team Computer run, fresh fine nodes over the HAL box (neck ±15, pitch ±15, yaw ±50, roll −15..15; sim mesh).
- `rollbox15.py`, `rollbox15.log`: copy of `rollbox_halfine.py` with roll −20..10, for roll-offset overlays (4.5° / 9° on top of policy roll).
- `boxa_bezel.py/.log`: box A with print/head.stl + left_eye/right_eye bezels via Woz projbez.py, vendored here as `projbez.py` (source razer ~/quack-core/woz/eyefit/projbez.py, not under git; sha1 in its header). Args: <odm b23317a robot dir> <odm print dir>.
- **m is empirical**: m = 1.73 mm is the worst cellmin−true seen over 3,967 random in-cell samples (table.py stage 3), not a proven bound.
- The HAL clamps final head targets regardless of these tables.

Outputs (`table_b23317a.npz`, `permesh.npz`, `table_validate.npy`) were copied to
gs://lj495412-bot-handoff-20261108/quack/atlas/projector_table_b23317a_20261124.tgz. That tgz is **NOT a backup**: the bucket
has a 1-day delete rule. Durable copies are this branch (`atlas/projector-clearance`) and razer `~/quack-core/atlas/projector_envelope/`.

## printclear_full.py (2026-12-01): printed head, no coarse-only cells

Closes the 2026-12-01 review blocker: earlier runs (table.py, projbez.py, boxa_bezel.py) refined a node with all
vertices only if its every-7th-vertex value was under 14 mm, and stage 3's m = 1.73 mm only covered refined cells.
printclear_full.py computes every node with all vertices x 5 antenna poses (no skip), on print/head.stl + left_eye.stl +
right_eye.stl (Open_Duck_Mini b23317a), for the coded HAL box (head.rs: neck +-15, pitch +-15, yaw +-50, roll -8..+5)
and box A (neck 0..65, pitch -22.5..45, yaw -160..160, roll -8..+5). It then samples random poses inside each box
(all cells, not only near ones) and reports the worst gap between the cell's corner minimum and the true value.
Results: printclear_full.log; arrays: printclear_full_HAL.npz, printclear_full_A.npz.

    python3 printclear_full.py <odm>/mini_bdx/robots/open_duck_mini_v2 <odm>/print --workers 7 --samples 20000

projbez.py now loads meshes in load(odm_dir, print_dir) instead of reading sys.argv at import, so it can be imported;
boxa_bezel.py calls P.load() and writes its npz next to the script. numpy and trimesh are pinned in requirements.txt.
Antennas are checked at 5 discrete poses (0/0 and the four +-90 corners), not continuously.
