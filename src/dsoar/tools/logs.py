"""dsoar-logs: analyse a DataFlash log from a DS session.

- Per-loop table (DSL): mean airspeed, energy at the same phase, peak load, radius.
- Wind reconstruction from DSA air data: w = v_ground - v_air, with v_air along the body x-axis rotated
  by an angle of attack estimated from the measured load factor. Then a tanh shear-layer fit of the
  along-wind component vs height above the crest. This gives the layer height (suggests DS_ZOFS), its
  thickness, and the upper-layer wind W, which compared with the station's W10 (DSWX) suggests DS_WK.

    dsoar-logs flight.bin [--cla 5.2 --clstar 0.5 --vc 16]
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class ShearFit:
    W: float  # upper-layer wind (along the mean wind direction), m/s
    zs: float  # layer centre height above crest, m
    delta: float  # layer thickness, m
    rms: float
    n: int


def quat_xaxis(q: np.ndarray) -> np.ndarray:
    """Body x and z axes in NED for quaternions (N,4) [w,x,y,z]."""
    w, x, y, z = q.T
    xb = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)], axis=1)
    zb = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], axis=1)
    return xb, zb


def reconstruct_wind(v: np.ndarray, q: np.ndarray, tas: np.ndarray, nz: np.ndarray, vc: float,
                     clstar: float = 0.5, cla: float = 5.2) -> np.ndarray:
    """Wind (N,3) NED from ground velocity, attitude, true airspeed and normal load factor.

    alpha ~ CL/CLa with CL = CL* * n * (Vc/V)^2 (CL* = lift coefficient at Vc, i.e. at max L/D)."""
    xb, zb = quat_xaxis(q)
    V = np.maximum(tas, 1.0)
    alpha = np.clip(clstar * nz * (vc / V) ** 2 / cla, -0.25, 0.25)
    vair = V[:, None] * (np.cos(alpha)[:, None] * xb + np.sin(alpha)[:, None] * zb)
    return v - vair


def profile(h, W, zs, delta):
    return 0.5 * W * (1 + np.tanh(2 * (h - zs) / delta))


def fit_shear(h: np.ndarray, u: np.ndarray) -> ShearFit:
    """Least-squares tanh fit; W solved in closed form for each (zs, delta) on a grid, then refined."""
    ok = np.isfinite(h) & np.isfinite(u)
    h, u = h[ok], u[ok]

    def solve(zs, d):
        f = 0.5 * (1 + np.tanh(2 * (h - zs) / d))
        W = float(np.dot(f, u) / max(np.dot(f, f), 1e-9))
        r = u - W * f
        return float(np.sqrt(np.mean(r * r))), W

    best = (math.inf, 0.0, 0.0, 1.0)
    zs_grid = np.arange(np.percentile(h, 2), np.percentile(h, 98), 0.5)
    for d in (0.5, 1, 2, 3, 4, 6, 8, 12, 16, 24):
        for zs in zs_grid:
            rms, W = solve(zs, d)
            if rms < best[0]:
                best = (rms, W, zs, d)
    rms, W, zs, d = best
    for step in (0.25, 0.1, 0.05):  # local refinement
        improved = True
        while improved:
            improved = False
            for dz, dd in ((step, 0), (-step, 0), (0, step * d), (0, -step * d)):
                r2, W2 = solve(zs + dz, max(0.2, d + dd))
                if r2 < rms - 1e-9:
                    rms, W, zs, d, improved = r2, W2, zs + dz, max(0.2, d + dd), True
    return ShearFit(W, zs, d, rms, len(h))


def along_wind(w: np.ndarray, dir_from_deg: float) -> np.ndarray:
    to = math.radians(dir_from_deg + 180.0)
    return w[:, 0] * math.cos(to) + w[:, 1] * math.sin(to)


# ------------------------------------------------------------------------------------------------
def load_bin(path: str) -> dict[str, list[dict]]:
    from pymavlink import mavutil

    mlog = mavutil.mavlink_connection(path)
    out: dict[str, list[dict]] = {"DSA": [], "DSL": [], "DSWX": [], "DSG": []}
    while True:
        m = mlog.recv_match(type=list(out))
        if m is None:
            break
        out[m.get_type()].append(m.to_dict())
    return out


def analyse(data: dict[str, list[dict]], vc: float, clstar: float, cla: float, h_range=(-40.0, 40.0)) -> str:
    lines = []
    dsl = data.get("DSL", [])
    if dsl:
        lines.append("loop  V m/s   E m   n_pk   R m")
        for r in dsl:
            lines.append(f"{r['N']:4d} {r['V']:6.1f} {r['E']:6.1f} {r['Npk']:5.1f} {r['R']:5.1f}")
    wx = [r for r in data.get("DSWX", []) if r.get("Ok", 1)]
    if not wx:
        lines.append("no accepted DSWX wind messages: cannot orient the shear fit")
        return "\n".join(lines)
    w10 = float(np.mean([r["W"] for r in wx]))
    dirs = np.radians([r["Dir"] for r in wx])
    dir_from = math.degrees(math.atan2(np.mean(np.sin(dirs)), np.mean(np.cos(dirs)))) % 360
    lines.append(f"station: W10 mean {w10:.1f} m/s from {dir_from:.0f} deg ({len(wx)} msgs)")
    dsa = data.get("DSA", [])
    if len(dsa) < 50:
        lines.append("too little DSA air data for a shear fit")
        return "\n".join(lines)
    a = {k: np.array([r[k] for r in dsa], dtype=float) for k in ("S", "H", "Tas", "VN", "VE", "VD", "Q1", "Q2",
                                                                   "Q3", "Q4", "Nz")}
    sel = (a["S"] > 0) & (a["H"] > h_range[0]) & (a["H"] < h_range[1]) & (a["Tas"] > 1.2 * vc)
    if sel.sum() < 50:
        lines.append("too little lee-side data (S>0) for a shear fit")
        return "\n".join(lines)
    v = np.stack([a["VN"], a["VE"], a["VD"]], 1)[sel]
    q = np.stack([a["Q1"], a["Q2"], a["Q3"], a["Q4"]], 1)[sel]
    w = reconstruct_wind(v, q, a["Tas"][sel], a["Nz"][sel], vc, clstar, cla)
    fit = fit_shear(a["H"][sel], along_wind(w, dir_from))
    lines.append(f"shear fit ({fit.n} samples, lee side): W={fit.W:.1f} m/s  layer centre {fit.zs:+.1f} m rel crest  "
                 f"thickness {fit.delta:.1f} m  rms {fit.rms:.2f} m/s")
    lines.append(f"suggest: DS_ZOFS {fit.zs:.1f}   DS_WK {fit.W / w10:.2f}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--vc", type=float, default=16.0)
    ap.add_argument("--clstar", type=float, default=0.5, help="lift coefficient at Vc (max L/D)")
    ap.add_argument("--cla", type=float, default=5.2, help="lift-curve slope /rad")
    a = ap.parse_args(argv)
    print(analyse(load_bin(a.log), a.vc, a.clstar, a.cla))


if __name__ == "__main__":
    main()
