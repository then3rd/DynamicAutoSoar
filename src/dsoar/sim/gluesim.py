"""Run the real vehicle script (vehicle/scripts/ds_soar.lua) on mocked ArduPilot bindings against the glider
simulator, optionally with ground-station wind (`wx_period`) delivered as encoded MAVLink COMMAND_LONG messages. This exercises the
glue: param table, site/origin handling, MAVLink decode + ACK, engagement and release, logging."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .closedloop import Scenario, fbwa, initial_state, site_table, station
from .glider import Glider
from .luahost import REPO, LuaHost
from .windfield import RidgeWind

SCRIPT = REPO / "vehicle" / "scripts" / "ds_soar.lua"
MOCK = REPO / "vehicle" / "tests" / "mock_ap.lua"


def lua_literal(o) -> str:
    if isinstance(o, dict):
        return "{" + ", ".join(f"{k} = {lua_literal(v)}" for k, v in o.items()) + "}"
    if isinstance(o, (list, tuple)):
        return "{" + ", ".join(lua_literal(v) for v in o) + "}"
    if isinstance(o, str):
        return repr(o).replace("'", '"')
    return repr(float(o))


def write_site(dirpath: Path, wf: RidgeWind, origin: dict, land: tuple | None = (-30.0, 0.0)) -> None:
    t = site_table(wf, land=land)
    t.update({"crest_lat": origin["lat"], "crest_lon": origin["lon"], "crest_alt": origin["alt"]})
    (dirpath / "ds_site.lua").write_text("return " + lua_literal(t) + "\n")


@dataclass
class GlueRun:
    texts: list
    logs: dict
    acks: list  # (command, result, seq)
    crashed: bool
    enable_calls: list
    states: list = field(default_factory=list)


def run_glue(sc: Scenario, site_dir: Path, events=(), wx_period: float | None = None, with_site: bool = True,
             wx_flags: float = 1.0, mode: float | None = 2) -> GlueRun:
    wf = RidgeWind(W=sc.W, dir_from=sc.dir_from, lee_az=sc.lee_az, delta0=sc.delta0, seed=sc.seed)
    origin = {"lat": 35.0, "lon": -118.0, "alt": 1000.0}
    if with_site:
        write_site(site_dir, wf, origin, sc.land)

    lua = LuaHost()
    lua.lua.execute(f'package.path = "{site_dir.as_posix()}/?.lua;" .. package.path')
    SIM = lua.lua.execute(MOCK.read_text())
    for k, v in origin.items():
        SIM.origin[k] = v
    SIM.params.DS_MODE = mode  # None: the script's own default
    chunk = lua.lua.execute(SCRIPT.read_text())
    fn = chunk[0]

    # initial aircraft state from the planner (separate Lua runtime to avoid touching the script's)
    ref = LuaHost()
    Site, Fsm = ref.require("ds/site"), ref.require("ds/fsm")
    site = Site.new(ref.table(site_table(wf)), ref.vec([0, 0, 0]))
    params = Fsm.new(ref.table({"VC": sc.glider.vc, "LDMAX": sc.glider.ld}), site).P
    p, v, q = initial_state(sc, ref, params, site, wf)
    gl = Glider(sc.glider, wf, p, v, q)

    events = sorted(events, key=lambda e: e[0])
    dt = 1.0 / sc.ctrl_hz
    next_call, next_wx, seq = 0.0, 0.0, 0
    crashed = False
    for i in range(int(sc.T * sc.ctrl_hz)):
        t = i * dt
        while events and events[0][0] <= t:
            _, name, val = events.pop(0)
            if name == "W":
                wf.W = val
            elif name.startswith("param:"):
                SIM.params[name[6:]] = val
            else:
                SIM[name] = val
        wf.step(dt)
        s = gl.sensors()
        SIM.t_ms = t * 1000.0
        for k, arr in (("pos", s["p"]), ("vel", s["v"]), ("quat", s["q"]), ("accel", s["f_body"])):
            SIM[k] = lua.table(list(map(float, arr)))
        SIM.eas = float(s["tas"])
        if wx_period and t >= next_wx:
            next_wx += wx_period
            spd, d = station(wf, sc.mast_h)
            seq += 1
            SIM.queue_command_long(lua.table({
                "param1": spd, "param2": d, "param3": spd * 1.2, "param4": spd, "param5": 0.5,
                "param6": float(seq), "param7": wx_flags, "command": 31010, "target_system": 1,
                "target_component": 1, "confirmation": 0}))
        if t >= next_call - 1e-9:
            res = fn()
            fn, delay = res[0], res[1]
            next_call = t + float(delay) / 1000.0
        if SIM.scripting_mode is not None and SIM.cmd is not None:
            w_cmd = np.radians([SIM.cmd[2], SIM.cmd[3], SIM.cmd[4]])
        else:
            w_cmd = fbwa(s["R"])
        if float(wf.above_ground(s["p"])) < 0:
            crashed = True
            break
        for _ in range(sc.substeps):
            gl.step(dt / sc.substeps, w_cmd)

    texts = [SIM.texts[i + 1] for i in range(len(SIM.texts))]
    acks = [(a.command, a.result, a.seq) for a in SIM.ack_results().values()]
    return GlueRun(texts, LuaHost.to_dict(SIM.logs), acks, crashed,
                   [SIM.enable_calls[i + 1] for i in range(len(SIM.enable_calls))])
