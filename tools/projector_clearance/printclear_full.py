"""Printed head + both bezels: ALL vertices x 5 antenna poses on EVERY node (no 14 mm coarse skip), plus an
in-cell sample check over ALL cells of each box (Spot, 2026-12-01; closes the 2026-12-01 review blocker).
Model: projbez.py (b23317a FK, tube r 7.2 mm, s -1.2..51.2, lens (46,-45,115.9), 8 deg down), variant 'print head + bezels'.
Boxes (deg from default = XML zero): HAL = coded head.rs box neck +-15 / pitch +-15 / yaw +-50 / roll -8..+5;
A = interim box neck 0..65 / pitch -22.5..45 / yaw -160..160 / roll -8..+5 (roll at the ruled limit).
Grid: 5 deg nodes from floor(lo/5)*5 to ceil(hi/5)*5 on every axis. Cell rule: a target is allowed if all 16 corner
nodes of its cell are >= BAR (4 + m, m = 1.73 mm from table.py stage 3). Sample check: uniform random poses inside each
box, true clearance computed the same way; reports the worst (cell corner min - true) and any sample under 4 mm in a
cell whose corners all pass.
Usage: python3 printclear_full.py <odm_robot_dir> <print_dir> [--workers N] [--samples N] [--out DIR]"""
import argparse, os, sys, itertools, time, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from multiprocessing import Pool
import projbez as P

VAR = 'print head + bezels'
BAR, HARD = 5.73, 4.0
BOXES = {'HAL': [(-15, 15), (-15, 15), (-50, 50), (-8, 5)],
         'A': [(0, 65), (-22.5, 45), (-160, 160), (-8, 5)]}


def axes(box): return [np.arange(np.floor(lo / 5) * 5, np.ceil(hi / 5) * 5 + 0.1, 5) for lo, hi in box]


def cellmin(T, ax, v):
    idx = []
    for k, x in enumerate(v):
        i = int(np.clip(np.floor((x - ax[k][0]) / 5), 0, len(ax[k]) - 2)); idx.append(slice(i, i + 2))
    return float(T[tuple(idx)].min())


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('odm'); ap.add_argument('print_dir')
    ap.add_argument('--workers', type=int, default=7); ap.add_argument('--samples', type=int, default=2000)
    ap.add_argument('--out', default=HERE); o = ap.parse_args()
    P.load(o.odm, o.print_dir)
    rng = np.random.default_rng(20261201)
    with Pool(o.workers) as pool:
        for name, box in BOXES.items():
            t = time.time(); ax = axes(box); nodes = list(itertools.product(*ax)); shape = [len(x) for x in ax]
            res = pool.map(P.job_full, [(VAR, v) for v in nodes], chunksize=20)
            T = np.array([r[2] for r in res]).reshape(shape); B = np.array([r[3] for r in res]).reshape(shape)
            parts = sorted({r[4] for r in res}); W = np.array([parts.index(r[4]) for r in res], np.int16).reshape(shape)
            i = int(np.argmin(T)); r = res[i]; j = int(np.argmin(B)); rb = res[j]
            print(f'[{name}] box {box} | {len(nodes)} nodes all-vertex x 5 antenna | {time.time()-t:.0f}s', flush=True)
            print(f'[{name}] worst node {r[2]:.2f} mm at neck/pitch/yaw/roll {tuple(float(x) for x in r[1])} part {r[4]} antennas {r[5]} '
                  f'| nodes < {BAR}: {int((T < BAR).sum())} | {"PASS" if T.min() >= BAR else "FAIL"} vs {BAR}', flush=True)
            print(f'[{name}] bezel min {rb[3]:.2f} mm at {tuple(float(x) for x in rb[1])}', flush=True)
            t = time.time(); lo = np.array([b[0] for b in box]); hi = np.array([b[1] for b in box])
            S = [tuple(float(x) for x in lo + rng.random(4) * (hi - lo)) for _ in range(o.samples)]
            sr = pool.map(P.job_full, [(VAR, v) for v in S], chunksize=10)
            tv = np.array([x[2] for x in sr]); cm = np.array([cellmin(T, ax, v) for v in S]); err = cm - tv
            k = int(np.argmax(err)); bad = int(((tv < HARD) & (cm >= BAR)).sum())
            print(f'[{name}] {o.samples} in-cell samples | {time.time()-t:.0f}s | min true {tv.min():.2f} mm | max (cell min - true) '
                  f'{err.max():.2f} mm at {tuple(round(x, 2) for x in S[k])} (m used 1.73) | samples < {HARD} mm in passing cells: {bad}', flush=True)
            np.savez(os.path.join(o.out, f'printclear_full_{name}.npz'), total_mm=T, bezel_mm=B, part_idx=W, parts=np.array(parts),
                     neck=ax[0], pitch=ax[1], yaw=ax[2], roll=ax[3], samples=np.array(S), sample_true_mm=tv, sample_cellmin_mm=cm)


if __name__ == '__main__':
    main()
