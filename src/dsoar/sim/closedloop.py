"""Closed-loop dynamic-soaring simulation: ridge wind field + rate-tracking glider + the vehicle's Lua
state machine (ds/fsm.lua), run at the controller rate. Used by tests and the `dsoar-sim` CLI.

Events let a scenario script pilot or system actions: (t, name, value), e.g. (40, "sw", 0),
(20, "wx_freeze", True), (30, "W", 4.0), (25, "stick", True), (10, "gps_ok", False).
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .glider import G, Glider, GliderParams, quat_from_dcm
from .luahost import LuaHost
from .sensors import SensorModel
from .windfield import RidgeWind


@dataclass
class Scenario:
    W: float = 10.0
    dir_from: float = 270.0
    lee_az: float = 90.0
    delta0: float = 2.0
    k_delta: float = 0.12
    gust_sigma: float = 0.0
    dir_sigma: float = 0.0
    seed: int = 0
    T: float = 60.0
    start: str = "top"  # "top" of the planned loop, or "slope" (upwind of crest, crosswind)
    start_hdg: float = 0.0  # slope start: heading offset, deg (180 = the other way along the crest)
    pos: tuple = (-25.0, None)  # slope start: m downwind of the crest, m above it (None: 20 above ground)
    v0: float | None = None  # initial airspeed (default 2.2*Vc)
    mast_h: float = 2.5
    ctrl_hz: float = 50.0
    substeps: int = 4
    params: dict = field(default_factory=dict)
    glider: GliderParams = field(default_factory=GliderParams)
    events: list = field(default_factory=list)
    site_offset: float = 0.0  # survey error: surveyed terrain is this much higher than the real terrain
    land: tuple | None = (-30.0, 0.0)  # landing point: m downwind of the crest, m along it
    noise: float = 0.0  # sensor error scale (sensors.py): 0 = ideal, 1 = realistic


@dataclass
class Result:
    rows: list
    transitions: list  # (t, state_name, reason)
    loops: list  # per-loop dicts from fsm.last_loop
    crashed: bool
    min_clear: float
    peak_n: float
    rms_path: float  # RMS radial+normal error / R while in LOOP

    @property
    def n_loops(self) -> int:
        return len(self.loops)

    def summary(self) -> str:
        s = [(f"loops={self.n_loops} crashed={self.crashed} min_clear={self.min_clear:.1f} m "
              f"peak_n={self.peak_n:.1f} g rms_path/R={self.rms_path:.3f}")]
        s += [f"  t={t:6.2f} -> {n} ({r})" for t, n, r in self.transitions]
        for lp in self.loops:
            s.append(f"  loop {lp['n']:3d}: V={lp['v']:5.1f} m/s  E={lp['e']:6.1f} m  n_pk={lp['npk']:4.1f}  "
                     f"R={lp['R']:5.1f}")
        return "\n".join(s)


def site_table(wf: RidgeWind, offset: float = 0.0, land: tuple | None = (-30.0, 0.0)) -> dict:
    """land: landing point, m downwind of the crest point and m along the crest."""
    prof = [[float(s), float(wf.terrain_h(s)) + offset] for s in range(-200, 501, 10)]
    t = {"name": "sim", "lee_az": wf.lee_az, "profile": prof}
    if land:
        t["land"] = {"s": land[0], "c": land[1], "h": float(wf.terrain_h(land[0])) + offset}
    return t


def station(wf: RidgeWind, mast_h: float) -> tuple[float, float]:
    """Ideal crest anemometer: (speed, direction-from deg)."""
    w = wf.wind(np.array([0.0, 0.0, -mast_h]))
    spd = math.hypot(w[0], w[1])
    return spd, (math.degrees(math.atan2(w[1], w[0])) + 180.0) % 360.0


def initial_state(sc: Scenario, host: LuaHost, fsm_params, site, wf: RidgeWind):
    v0 = sc.v0 or 2.2 * sc.glider.vc
    if sc.start == "top":
        plan = host.require("ds/plan")
        _, wdir = station(wf, sc.mast_h)
        L = plan.make(fsm_params, site, wdir if fsm_params.WX_USE > 0 else None, v0, None, 0)
        gd = host.require("ds/guidance")
        p = np.array([gd.point(L, math.pi / 2)[k] for k in "xyz"])
        e1 = np.array([L.e1[k] for k in "xyz"])
        e2 = np.array([L.e2[k] for k in "xyz"])
        tangent = -e1  # d/dth of C at th=90
        # bank into the turn: lift toward the centre (-e2) plus 1 g up
        lift = -e2 * v0 * v0 / L.R + np.array([0, 0, -G])
    else:  # slope: flying crosswind near the crest
        lee = wf.lee_unit()
        s0, h0 = sc.pos
        if h0 is None:
            h0 = float(wf.terrain_h(s0)) + 20.0
        p = np.array([s0 * lee[0], s0 * lee[1], -h0])
        a = math.radians(wf.lee_az + 90 + sc.start_hdg)
        tangent = np.array([math.cos(a), math.sin(a), 0.0])
        lift = np.array([0, 0, -G])
    va = tangent * v0
    xb = tangent / np.linalg.norm(tangent)
    zb = -(lift - np.dot(lift, xb) * xb)
    zb /= np.linalg.norm(zb)
    yb = np.cross(zb, xb)
    q = quat_from_dcm(np.column_stack([xb, yb, zb]))
    v = va + wf.wind(p)
    return p, v, q


def fbwa(R: np.ndarray, pitch_trim_deg: float = -4.0) -> np.ndarray:
    """Hands-off FBWA: roll and pitch attitude hold -> body rate commands (rad/s)."""
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    e_roll, e_pitch = -roll / 0.4, (math.radians(pitch_trim_deg) - pitch) / 0.5
    # euler-rate demands -> body rates
    return np.array([e_roll, e_pitch * math.cos(roll), -e_pitch * math.sin(roll)])


def ridge_wind(sc: Scenario) -> RidgeWind:
    return RidgeWind(W=sc.W, dir_from=sc.dir_from, lee_az=sc.lee_az, delta0=sc.delta0, k_delta=sc.k_delta,
                     gust_sigma=sc.gust_sigma, dir_sigma=sc.dir_sigma, seed=sc.seed)


def run(sc: Scenario, csv_path: Path | None = None) -> Result:
    wf = ridge_wind(sc)
    host = LuaHost()
    Site = host.require("ds/site")
    Fsm = host.require("ds/fsm")
    gd = host.require("ds/guidance")
    site = Site.new(host.table(site_table(wf, sc.site_offset, sc.land)), host.vec([0, 0, 0]))
    params = {"VC": sc.glider.vc, "LDMAX": sc.glider.ld}
    params.update(sc.params)
    lparams = host.table(params)
    fsm = Fsm.new(lparams, site)
    full_params = fsm.P

    p, v, q = initial_state(sc, host, full_params, site, wf)
    gl = Glider(sc.glider, wf, p, v, q)

    flags = {"ekf_ok": True, "gps_ok": True, "rc_ok": True, "mode_ok": True, "fence_ok": True,
             "overrun": False, "sw": 2, "land": False, "stick": False}
    wx_frozen, wx_age, wx_last = False, 0.0, None
    W_override = None
    events = sorted(sc.events, key=lambda e: e[0])
    dt = 1.0 / sc.ctrl_hz
    rows, transitions, loops = [], [], []
    last_state, last_loop_n = None, 0
    crashed, min_clear, peak_n = False, math.inf, 0.0
    path_err = []
    sensors = SensorModel(sc.noise, dt, sc.seed)

    nsteps = int(sc.T * sc.ctrl_hz)
    for i in range(nsteps):
        t = i * dt
        while events and events[0][0] <= t:
            _, name, val = events.pop(0)
            if name == "wx_freeze":
                wx_frozen = bool(val)
            elif name == "W":
                W_override = float(val)
                wf.W = W_override
            elif name == "dir_from":
                wf.dir_from = float(val)
            elif name.startswith("P:"):  # in-flight DS parameter change, e.g. ("P:HMARG", 40)
                fsm.set_params(fsm, host.table({name[2:]: val}))
            else:
                flags[name] = val
        wf.step(dt)
        sens = gl.sensors()  # truth: physics and metrics
        meas = sensors.apply(sens)  # what the controller sees
        if not wx_frozen or wx_last is None:
            wx_last, wx_age = station(wf, sc.mast_h), 0.0
        else:
            wx_age += dt
        s = {
            "t": t, "p": host.vec(meas["p"]), "v": host.vec(meas["v"]), "q": host.quat(meas["q"]),
            "f_body": host.vec(meas["f_body"]), "tas": meas["tas"],
        }
        if full_params.WX_USE > 0:  # ground-station wind is a later-stage option
            s["wx"] = host.table({"W": wx_last[0], "dir_from": wx_last[1], "age": wx_age})
        s.update(flags)
        out = fsm.update(fsm, host.table(s))
        st = int(out.state)
        if st != last_state:
            transitions.append((t, Fsm.NAMES[st], out.reason))
            last_state = st
        if fsm.last_loop is not None and int(fsm.last_loop.n) != last_loop_n:
            last_loop_n = int(fsm.last_loop.n)
            loops.append({**LuaHost.to_dict(fsm.last_loop), "t": t})
        if out.engage:
            w_cmd = np.radians([out.p, out.q, out.r])
        else:  # base mode stand-in (FBWA-like): level wings, hold a slight nose-down glide attitude
            w_cmd = fbwa(meas["R"])
        lg = LuaHost.to_dict(out.log)
        if sc.noise and "er" in lg:  # the Lua logs the path error it perceives: report the true one
            pr = gd.project(fsm.L, host.vec(sens["p"]), host.vec(sens["v"]))
            lg.update(th=pr.th, er=pr.e_r, en=pr.e_n, R=fsm.L.R)
        clr = float(wf.above_ground(sens["p"]))
        min_clear = min(min_clear, clr)
        peak_n = max(peak_n, sens["n"])
        if st == 2 and "er" in lg:
            path_err.append((lg["er"] ** 2 + lg["en"] ** 2) / lg["R"] ** 2)
        rows.append({
            "t": t, "state": st, "x": sens["p"][0], "y": sens["p"][1], "h": -sens["p"][2], "tas": sens["tas"],
            "gs": float(np.linalg.norm(sens["v"])), "n": sens["n"], "alpha": math.degrees(sens["alpha"]),
            "clear": clr, "wind": float(np.linalg.norm(sens["wind"][:2])), "th": lg.get("th", float("nan")),
            "er": lg.get("er", float("nan")), "en": lg.get("en", float("nan")), "R": lg.get("R", float("nan")),
            "ncmd": lg.get("ncmd", float("nan")), "p_cmd": out.p, "q_cmd": out.q, "r_cmd": out.r,
            "vn": sens["v"][0], "ve": sens["v"][1], "vd": sens["v"][2], "q1": sens["q"][0], "q2": sens["q"][1],
            "q3": sens["q"][2], "q4": sens["q"][3], "s": float(wf.to_ridge(sens["p"])[0]),
            "wind_n": sens["wind"][0], "wind_e": sens["wind"][1],
        })
        if clr < 0:
            crashed = True
            break
        for _ in range(sc.substeps):
            gl.step(dt / sc.substeps, w_cmd)

    if csv_path:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    rms = math.sqrt(sum(path_err) / len(path_err)) if path_err else float("nan")
    return Result(rows, transitions, loops, crashed, min_clear, peak_n, rms)


def main(argv=None):
    ap = argparse.ArgumentParser(description="closed-loop DS sim (Lua guidance in the loop)")
    ap.add_argument("--W", type=float, default=10.0)
    ap.add_argument("--T", type=float, default=60.0)
    ap.add_argument("--delta0", type=float, default=2.0)
    ap.add_argument("--gust", type=float, default=0.0, help="gust sigma, fraction of W")
    ap.add_argument("--dir-sigma", type=float, default=0.0)
    ap.add_argument("--dir-from", type=float, default=270.0)
    ap.add_argument("--noise", type=float, default=0.0, help="sensor error scale: 0 ideal, 1 realistic")
    ap.add_argument("--start", default="top", choices=["top", "slope"])
    ap.add_argument("--nmax", type=float, default=6.0)
    ap.add_argument("--vc", type=float, default=16.0)
    ap.add_argument("--ld", type=float, default=20.0)
    ap.add_argument("--set", nargs="*", default=[], help="DS params, e.g. TILT=40 ZOFS=2")
    ap.add_argument("--csv", type=Path, default=Path("out/closedloop.csv"))
    ap.add_argument("--plot", nargs="?", const="out/closedloop.png", help="save a summary figure (needs dsoar[viz])")
    ap.add_argument("--show", action="store_true", help="also open the summary figure in a window")
    ap.add_argument("--animate", nargs="?", const="", help="replay the run; .gif/.mp4 path saves, bare flag opens a window")
    ap.add_argument("--speed", type=float, default=2.0, help="replay speed for --animate")
    a = ap.parse_args(argv)
    params = {"NMAX": a.nmax}
    for kv in a.set:
        k, v = kv.split("=")
        params[k.upper()] = float(v)
    sc = Scenario(W=a.W, T=a.T, delta0=a.delta0, gust_sigma=a.gust, dir_sigma=a.dir_sigma, dir_from=a.dir_from,
                  start=a.start, params=params, glider=GliderParams(vc=a.vc, ld=a.ld),
                  noise=a.noise)
    res = run(sc, a.csv)
    print(res.summary())
    print(f"csv: {a.csv}")
    if a.plot or a.show or a.animate is not None:
        from . import viz

        if a.plot or a.show:
            viz.plot(res, ridge_wind(sc), a.plot, show=a.show, nmax=a.nmax)
            if a.plot:
                print(f"plot: {a.plot}")
        if a.animate is not None:
            viz.animate(res, ridge_wind(sc), a.animate or None, speed=a.speed)
            if a.animate:
                print(f"animation: {a.animate}")


if __name__ == "__main__":
    main()
