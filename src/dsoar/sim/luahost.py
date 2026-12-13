"""Run the vehicle's pure-Lua modules (vehicle/scripts/modules/ds/*) under Lua 5.3 via lupa, the same
Lua version ArduPilot embeds, so the simulator exercises the exact code that flies."""

from __future__ import annotations

from pathlib import Path

import lupa.lua53 as lupa

REPO = Path(__file__).resolve().parents[3]
MODULES = REPO / "vehicle" / "scripts" / "modules"
SITES = REPO / "vehicle" / "sites"


class LuaHost:
    def __init__(self):
        self.lua = lupa.LuaRuntime(unpack_returned_tuples=True)
        self.lua.execute(f'package.path = "{MODULES.as_posix()}/?.lua;" .. package.path')
        self.require = self.lua.globals().require

    def table(self, d=None, **kw):
        """Recursively convert dicts/sequences/numpy vectors to Lua tables."""
        if d is None:
            d = kw
        return self._conv(d)

    def _conv(self, o):
        if lupa.lua_type(o) is not None:  # already a Lua object
            return o
        if isinstance(o, dict):
            return self.lua.table_from({k: self._conv(v) for k, v in o.items()})
        if isinstance(o, (list, tuple)):
            return self.lua.table_from([self._conv(v) for v in o])
        if hasattr(o, "tolist"):
            o = o.tolist()
            return self._conv(o) if isinstance(o, list) else o
        return o

    def vec(self, a):
        return self.lua.table_from({"x": float(a[0]), "y": float(a[1]), "z": float(a[2])})

    def quat(self, q):
        return self.lua.table_from({"w": float(q[0]), "x": float(q[1]), "y": float(q[2]), "z": float(q[3])})

    @staticmethod
    def to_dict(t) -> dict:
        if t is None:
            return {}
        return {k: (LuaHost.to_dict(v) if lupa.lua_type(v) == "table" else v) for k, v in t.items()}
