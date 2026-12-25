import math

import numpy as np
import pytest

from dsoar.sim.closedloop import Scenario, run
from dsoar.sim.luahost import LuaHost
from dsoar.tools.logs import analyse, fit_shear, profile, reconstruct_wind
from dsoar.tools.site import build_site, ne_offset, to_lua


def test_fit_shear_synthetic():
    rng = np.random.default_rng(0)
    h = rng.uniform(-20, 20, 2000)
    u = profile(h, 11.0, 1.5, 4.0) + rng.normal(0, 0.5, h.size)
    f = fit_shear(h, u)
    assert f.W == pytest.approx(11.0, abs=0.3)
    assert f.zs == pytest.approx(1.5, abs=0.4)
    assert f.delta == pytest.approx(4.0, rel=0.25)


@pytest.fixture(scope="module")
def sim_rows():
    return run(Scenario(W=10, T=40)).rows


def test_wind_reconstruction_from_sim(sim_rows):
    r = [x for x in sim_rows if x["state"] == 2]
    v = np.array([[x["vn"], x["ve"], x["vd"]] for x in r])
    q = np.array([[x["q1"], x["q2"], x["q3"], x["q4"]] for x in r])
    w = reconstruct_wind(v, q, np.array([x["tas"] for x in r]), np.array([x["n"] for x in r]), vc=16, clstar=0.35)
    true = np.array([[x["wind_n"], x["wind_e"]] for x in r])
    err = np.hypot(w[:, 0] - true[:, 0], w[:, 1] - true[:, 1])
    assert np.median(err) < 1.0  # m/s, with alpha correction from load factor


def test_analyse_suggests_zofs_and_wk(sim_rows):
    rows = [x for x in sim_rows if x["state"] == 2]
    dsa = [{"S": x["s"], "H": x["h"], "Tas": x["tas"], "VN": x["vn"], "VE": x["ve"], "VD": x["vd"], "Q1": x["q1"],
            "Q2": x["q2"], "Q3": x["q3"], "Q4": x["q4"], "Nz": x["n"]} for x in rows]
    data = {"DSA": dsa, "DSL": [], "DSWX": [{"W": 9.5, "Dir": 270.0, "Ok": 1}] * 20, "DSG": []}
    rep = analyse(data, vc=16, clstar=0.35, cla=5.2)
    line = next(ln for ln in rep.splitlines() if ln.startswith("shear fit"))
    W = float(line.split("W=")[1].split()[0])
    zs = float(line.split("layer centre")[1].split()[0])
    assert W == pytest.approx(10, rel=0.12)
    # sim layer centre droops from +1 m at the crest; the loop samples it ~30-70 m downwind
    assert -4.5 < zs < 1.5
    assert "DS_WK" in rep


def test_site_tool_roundtrip(tmp_path):
    lat0, lon0, alt0 = 35.5, -118.3, 1500.0
    rows = [{"kind": "crest", "lat": lat0, "lon": lon0, "alt": alt0}]
    lee_az = 100.0
    for s, h in [(-60, -30), (-20, -10), (10, -8), (30, -25), (80, -55), (150, -80)]:
        n, e = s * math.cos(math.radians(lee_az)), s * math.sin(math.radians(lee_az))
        rows.append({"kind": "profile", "lat": lat0 + math.degrees(n / 6378137.0),
                     "lon": lon0 + math.degrees(e / (6378137.0 * math.cos(math.radians(lat0)))), "alt": alt0 + h})
    n, e = -25 * math.cos(math.radians(lee_az)) - 40 * math.sin(math.radians(lee_az)), \
        -25 * math.sin(math.radians(lee_az)) + 40 * math.cos(math.radians(lee_az))  # 25 m upwind, 40 m along
    rows.append({"kind": "land", "lat": lat0 + math.degrees(n / 6378137.0),
                 "lon": lon0 + math.degrees(e / (6378137.0 * math.cos(math.radians(lat0)))), "alt": alt0 - 12})
    site = build_site(rows, "test", lee_az)
    assert site["lee_az"] == pytest.approx(lee_az, abs=1)
    n, e = ne_offset(lat0, lon0, rows[3]["lat"], rows[3]["lon"])
    assert math.hypot(n, e) == pytest.approx(10, abs=0.01)
    (tmp_path / "ds_site.lua").write_text(to_lua(site))
    host = LuaHost()
    host.lua.execute(f'package.path = "{tmp_path.as_posix()}/?.lua;" .. package.path')
    t = host.require("ds_site")
    s = host.require("ds/site").new(t, host.vec([0, 0, 0]))
    assert s.terrain_h(s, 30) == pytest.approx(-25, abs=0.2)
    assert (s.land.s, s.land.c, s.land.h) == pytest.approx((-25, 40, -12), abs=0.1)
    assert s.terrain_h(s, 55) == pytest.approx(-40, abs=0.3)
